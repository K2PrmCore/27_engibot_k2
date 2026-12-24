#include "engibot_hardware/devices/dji_motor.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace engibot_hardware
{

namespace
{

constexpr std::int32_t kEncoderCountsPerRev = 8192;
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kRpmToRadPerSec = kTwoPi / 60.0;
constexpr double kRadPerCount = kTwoPi / static_cast<double>(kEncoderCountsPerRev);

double read_number(
    const std::unordered_map<std::string, std::string> & params,
    const char * name, double fallback)
{
    const auto it = params.find(name);
    if (it == params.end()) {
        return fallback;
    }
    const auto & text = it->second;
    char * end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno == ERANGE || end == text.c_str() || end != text.c_str() + text.size() ||
        !std::isfinite(value)) {
        throw std::invalid_argument(
            std::string(name) + " 必须是有限数值，实际为 '" + text + "'");
    }
    return value;
}

double read_positive_required(
    const std::unordered_map<std::string, std::string> & params,
    const char * name)
{
    const auto it = params.find(name);
    if (it == params.end()) {
        throw std::invalid_argument(std::string("缺少必需参数 ") + name);
    }
    const double value = read_number(params, name, 0.0);
    if (value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须为有限正数");
    }
    return value;
}

}  // namespace

CallbackReturn DjiMotor::on_init(const hardware_interface::ComponentInfo & info)
{
    const auto & params = info.parameters;
    try {
        std::string id_text;
        if (const auto it = params.find("esc_id"); it != params.end()) {
            id_text = it->second;
        } else if (const auto fallback = params.find("slave_id"); fallback != params.end()) {
            id_text = fallback->second;
        } else {
            throw std::invalid_argument("缺少 esc_id（或回退 slave_id）参数");
        }
        const int esc_id = std::stoi(id_text, nullptr, 0);
        if (esc_id < 1 || esc_id > 8) {
            throw std::invalid_argument("DJI esc_id 必须在 [1, 8] 范围内");
        }
        esc_id_ = static_cast<std::uint8_t>(esc_id);
        rx_can_id_ = 0x200U + esc_id_;
        tx_can_id_ = (esc_id_ <= 4) ? 0x200U : 0x1FFU;
        tx_byte_offset_ = static_cast<std::size_t>((esc_id_ - 1) % 4) * 2U;

        direction_ = read_number(params, "direction", 1.0);
        if (direction_ != 1.0 && direction_ != -1.0) {
            throw std::invalid_argument("direction 必须是 +1 或 -1");
        }
        gear_ratio_ = read_number(params, "gear_ratio", 1.0);
        if (gear_ratio_ <= 0.0 || !std::isfinite(gear_ratio_ * gear_ratio_)) {
            throw std::invalid_argument("gear_ratio 必须为正且其平方有限");
        }
        internal_gear_ratio_ = read_number(params, "internal_gear_ratio", 3591.0 / 187.0);
        if (internal_gear_ratio_ <= 0.0) {
            throw std::invalid_argument("internal_gear_ratio 必须为正");
        }
        raw_current_max_ = read_number(params, "raw_current_max", 16384.0);
        if (raw_current_max_ <= 0.0) {
            throw std::invalid_argument("raw_current_max 必须为正");
        }
        zero_offset_rad_ = read_number(params, "zero_offset_rad", 0.0);

        max_velocity_ = read_positive_required(params, "v_limit");
        max_torque_ = read_positive_required(params, "t_limit");
        max_kp_ = read_positive_required(params, "max_kp");
        max_kd_ = read_positive_required(params, "max_kd");
        max_temperature_ = read_number(params, "max_motor_temperature", 80.0);
        if (max_temperature_ <= 0.0) {
            throw std::invalid_argument("max_motor_temperature 必须为正");
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(*get_logger(), "DJI 电机 %s：%s", info.name.c_str(), error.what());
        return CallbackReturn::ERROR;
    }

    disable_frame_ = {};
    disable_frame_.can_id = tx_can_id_;
    disable_frame_.can_dlc = 8;

    state_interfaces_.assign(kStateInterfaceCount, 0.0);
    command_interfaces_.assign(kCommandInterfaceCount, 0.0);
    encoder_initialized_ = false;
    last_ecd_ = 0;
    total_ecd_ = 0;
    over_temperature_ = false;
    enabled_.store(false);

    RCLCPP_INFO(
        *get_logger(),
        "DJI 电机 %s 初始化完成：esc_id=%u rx=0x%X tx=0x%X offset=%zu "
        "direction=%+.0f gear_ratio=%g internal_ratio=%.4f t_limit=%.3f",
        info.name.c_str(), esc_id_, rx_can_id_, tx_can_id_, tx_byte_offset_,
        direction_, gear_ratio_, internal_gear_ratio_, max_torque_);
    return CallbackReturn::SUCCESS;
}

CanReadResult DjiMotor::read(const struct can_frame & frame)
{
    if (state_interfaces_.size() < kStateInterfaceCount) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DJI 电机 %s 状态接口未正确初始化", get_name().c_str());
        return CanReadResult::ERROR;
    }
    if (frame.can_id != rx_can_id_) {
        return CanReadResult::NOT_FOR_ME;
    }
    if (frame.can_dlc != 8) {
        return CanReadResult::ERROR;
    }

    // C620/C610 官方大端反馈：[0..1] 编码器 0..8191, [2..3] 转速 rpm,
    // [4..5] 实际转矩电流 raw, [6] 温度 ℃。
    const std::uint16_t ecd =
        static_cast<std::uint16_t>((static_cast<std::uint16_t>(frame.data[0]) << 8) | frame.data[1]);
    if (ecd >= static_cast<std::uint16_t>(kEncoderCountsPerRev)) {
        return CanReadResult::ERROR;
    }
    const auto speed_rpm = static_cast<std::int16_t>(
        (static_cast<std::uint16_t>(frame.data[2]) << 8) | frame.data[3]);
    const auto raw_current = static_cast<std::int16_t>(
        (static_cast<std::uint16_t>(frame.data[4]) << 8) | frame.data[5]);
    const double temperature = static_cast<double>(frame.data[6]);

    if (!encoder_initialized_) {
        last_ecd_ = ecd;
        total_ecd_ = static_cast<std::int64_t>(ecd);
        encoder_initialized_ = true;
    } else {
        std::int32_t delta = static_cast<std::int32_t>(ecd) - static_cast<std::int32_t>(last_ecd_);
        if (delta > kEncoderCountsPerRev / 2) {
            delta -= kEncoderCountsPerRev;
        } else if (delta < -kEncoderCountsPerRev / 2) {
            delta += kEncoderCountsPerRev;
        }
        total_ecd_ += static_cast<std::int64_t>(delta);
        last_ecd_ = ecd;
    }

    const double motor_pos =
        (static_cast<double>(total_ecd_) * kRadPerCount) / internal_gear_ratio_;
    const double motor_vel =
        (static_cast<double>(speed_rpm) * kRpmToRadPerSec) / internal_gear_ratio_;
    const double motor_eff =
        (static_cast<double>(raw_current) / raw_current_max_) * max_torque_;

    const double signed_ratio = direction_ * gear_ratio_;
    state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)] =
        (motor_pos - zero_offset_rad_) / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)] =
        motor_vel / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)] =
        motor_eff * signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE)] = temperature;

    if (temperature >= max_temperature_) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 2000,
            "DJI 电机 %s 温度过高：%.1f >= %.1f，正在失能",
            get_name().c_str(), temperature, max_temperature_);
        over_temperature_ = true;
        enabled_.store(false);
        state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)] = kErrorOvertemp;
    } else {
        over_temperature_ = false;
        state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)] =
            enabled_.load() ? kErrorEnabled : kErrorDisabled;
    }

    return CanReadResult::SUCCESS;
}

void DjiMotor::pack_current(
    std::unordered_map<std::uint32_t, struct can_frame> & frames,
    std::int16_t raw_current) const
{
    auto [it, inserted] = frames.try_emplace(tx_can_id_, can_frame{});
    if (inserted) {
        it->second.can_id = tx_can_id_;
        it->second.can_dlc = 8;
    }
    const auto bits = static_cast<std::uint16_t>(raw_current);
    it->second.data[tx_byte_offset_] = static_cast<std::uint8_t>((bits >> 8) & 0xFFU);
    it->second.data[tx_byte_offset_ + 1U] = static_cast<std::uint8_t>(bits & 0xFFU);
}

CanWriteResult DjiMotor::write(std::unordered_map<std::uint32_t, struct can_frame> & frames)
{
    if (command_interfaces_.size() < kCommandInterfaceCount ||
        state_interfaces_.size() < kStateInterfaceCount) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DJI 电机 %s 接口未正确初始化", get_name().c_str());
        return CanWriteResult::ERROR;
    }

    const double enable = command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)];
    if (over_temperature_ || enable != 1.0 || !encoder_initialized_) {
        enabled_.store(false);
        pack_current(frames, 0);
        return CanWriteResult::SUCCESS;
    }

    const double pos_cmd = command_interfaces_[static_cast<std::size_t>(CommandIndex::POSITION)];
    const double vel_cmd = command_interfaces_[static_cast<std::size_t>(CommandIndex::VELOCITY)];
    const double eff_cmd = command_interfaces_[static_cast<std::size_t>(CommandIndex::TORQUE)];
    const double kp = command_interfaces_[static_cast<std::size_t>(CommandIndex::KP)];
    const double kd = command_interfaces_[static_cast<std::size_t>(CommandIndex::KD)];
    if (!std::isfinite(pos_cmd) || !std::isfinite(vel_cmd) || !std::isfinite(eff_cmd) ||
        !std::isfinite(kp) || !std::isfinite(kd) || kp < 0.0 || kd < 0.0) {
        return CanWriteResult::ERROR;
    }

    // 使能握手首拍输出零电流并置 enabled_，待下次 read() 更新 error_label=1 完成确认。
    if (!enabled_.load()) {
        enabled_.store(true);
        pack_current(frames, 0);
        return CanWriteResult::SUCCESS;
    }

    const double pos_meas = state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)];
    const double vel_meas = state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)];
    const double ratio_sq = gear_ratio_ * gear_ratio_;
    const double kp_eff = std::clamp(kp, 0.0, max_kp_ * ratio_sq);
    const double kd_eff = std::clamp(kd, 0.0, max_kd_ * ratio_sq);

    const double joint_tau = kp_eff * (pos_cmd - pos_meas) +
        kd_eff * (vel_cmd - vel_meas) + eff_cmd;
    const double signed_ratio = direction_ * gear_ratio_;
    const double motor_tau = std::clamp(joint_tau / signed_ratio, -max_torque_, max_torque_);
    const long raw_long = std::lround((motor_tau / max_torque_) * raw_current_max_);
    const long raw_limit = static_cast<long>(raw_current_max_);
    const auto raw_cmd = static_cast<std::int16_t>(std::clamp(raw_long, -raw_limit, raw_limit));
    if (!std::isfinite(joint_tau) || !std::isfinite(motor_tau)) {
        return CanWriteResult::ERROR;
    }

    pack_current(frames, raw_cmd);
    return CanWriteResult::SUCCESS;
}

std::vector<std::uint32_t> DjiMotor::get_receive_can_ids() const
{
    return {rx_can_id_};
}

std::vector<can_frame> DjiMotor::get_disable_frames()
{
    return {disable_frame_};
}

CallbackReturn DjiMotor::on_configure(std::vector<can_frame> &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn DjiMotor::on_activate(std::vector<can_frame> &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn DjiMotor::on_deactivate(std::vector<can_frame> & frames)
{
    enabled_.store(false);
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DjiMotor::on_cleanup(std::vector<can_frame> & frames)
{
    enabled_.store(false);
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DjiMotor::on_shutdown(std::vector<can_frame> & frames)
{
    enabled_.store(false);
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DjiMotor::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    if (state_interfaces_.size() < kStateInterfaceCount) {
        RCLCPP_ERROR(
            *get_logger(), "DJI 电机 %s 状态接口缓冲区无效：%zu",
            get_name().c_str(), state_interfaces_.size());
        return interfaces;
    }
    interfaces.reserve(kStateInterfaceCount);
    interfaces.emplace_back(
        get_name(), "position", &state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)]);
    interfaces.emplace_back(
        get_name(), "velocity", &state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)]);
    interfaces.emplace_back(
        get_name(), "effort", &state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)]);
    interfaces.emplace_back(
        get_name(), "temperature",
        &state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE)]);
    interfaces.emplace_back(
        get_name(), "error_label", &state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)]);
    return interfaces;
}

std::vector<hardware_interface::CommandInterface> DjiMotor::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;
    if (command_interfaces_.size() < kCommandInterfaceCount) {
        RCLCPP_ERROR(
            *get_logger(), "DJI 电机 %s 命令接口缓冲区无效：%zu",
            get_name().c_str(), command_interfaces_.size());
        return interfaces;
    }
    interfaces.reserve(kCommandInterfaceCount);
    interfaces.emplace_back(
        get_name(), "position",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::POSITION)]);
    interfaces.emplace_back(
        get_name(), "velocity",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::VELOCITY)]);
    interfaces.emplace_back(
        get_name(), "effort",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::TORQUE)]);
    interfaces.emplace_back(
        get_name(), "kp", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KP)]);
    interfaces.emplace_back(
        get_name(), "kd", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KD)]);
    interfaces.emplace_back(
        get_name(), "enable",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)]);
    return interfaces;
}

}  // namespace engibot_hardware
