#include "engibot_hardware/devices/dm_motor.hpp"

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

inline std::uint16_t float_to_uint(double value, float minimum, float maximum, int bits)
{
    // 按电机协议量程限幅后，沿用原来的 float 量化和截断方式。
    const float bounded = static_cast<float>(std::clamp<double>(value, minimum, maximum));
    return static_cast<std::uint16_t>((bounded - minimum) * ((1 << bits) - 1) / (maximum - minimum));
}

inline float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    // 按给定范围与位宽将无符号整数还原为浮点数。
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

}  // namespace

CallbackReturn DMMotor::on_init(const hardware_interface::ComponentInfo & info)
{
    const auto & params = info.parameters;

    const auto read_number = [&params](const char * name, double fallback) {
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
    };

    try {
        direction_ = read_number("direction", 1.0);
        gear_ratio_ = read_number("gear_ratio", 1.0);
        zero_offset_rad_ = read_number("zero_offset_rad", 0.0);
        if (direction_ != 1.0 && direction_ != -1.0) {
            throw std::invalid_argument("direction 必须是 +1 或 -1");
        }
        const double ratio_squared = gear_ratio_ * gear_ratio_;
        if (gear_ratio_ <= 0.0 || ratio_squared == 0.0 || !std::isfinite(ratio_squared)) {
            throw std::invalid_argument("gear_ratio 必须为正，且其平方为有限非零值");
        }

        position_continuous_ = false;
        if (const auto it = params.find("position_continuous"); it != params.end()) {
            const auto & value = it->second;
            if (value == "true" || value == "True" || value == "1") {
                position_continuous_ = true;
            } else if (value != "false" && value != "False" && value != "0") {
                throw std::invalid_argument("position_continuous 必须是 true 或 false");
            }
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s：%s", info.name.c_str(), error.what());
        return CallbackReturn::ERROR;
    }

    // 读取从机与主机 CAN ID。
    try {
        const int slave_id = std::stoi(params.at("slave_id"), nullptr, 0);
        const int master_id = std::stoi(params.at("master_id"), nullptr, 0);

        if (slave_id < 0 || slave_id > 0x7FF) {
            RCLCPP_ERROR(*get_logger(), "slave_id %d 超出范围 [0, 2047]", slave_id);
            return CallbackReturn::ERROR;
        }
        if (master_id < 0 || master_id > 0xFF) {
            RCLCPP_ERROR(*get_logger(), "master_id %d 超出范围 [0, 255]", master_id);
            return CallbackReturn::ERROR;
        }
        slave_id_ = static_cast<std::uint8_t>(slave_id);
        master_id_ = static_cast<std::uint32_t>(master_id);
    } catch (const std::exception &) {
        RCLCPP_ERROR(
            *get_logger(), "DM 电机 %s 的 slave_id 或 master_id 未指定或无效",
            get_name().c_str());
        return CallbackReturn::ERROR;
    }

    // 读取电机协议限幅参数。
    const auto read_positive_limit = [&params](const char * name) {
        const float value = std::stof(params.at(name));
        if (!std::isfinite(value) || value <= 0.0f) {
            throw std::invalid_argument(std::string(name) + " 必须是有限正数");
        }
        return value;
    };
    try {
        limits_.max_position = read_positive_limit("p_limit");
        limits_.min_position = -read_positive_limit("p_limit");
        limits_.max_velocity = read_positive_limit("v_limit");
        limits_.min_velocity = -read_positive_limit("v_limit");
        limits_.max_torque = read_positive_limit("t_limit");
        limits_.min_torque = -read_positive_limit("t_limit");
        limits_.max_kp = read_positive_limit("max_kp");
        limits_.max_kd = read_positive_limit("max_kd");
    } catch (const std::exception &) {
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s 的限幅参数未指定或无效", get_name().c_str());
        return CallbackReturn::ERROR;
    }

    // 读取安全温度阈值。
    try {
        if (const auto it = params.find("max_motor_temperature"); it != params.end()) {
            max_rotor_temperature_ = std::stod(it->second);
        }
        if (const auto it = params.find("max_mos_temperature"); it != params.end()) {
            max_mos_temperature_ = std::stod(it->second);
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(
            *get_logger(), "DM 电机 %s 的温度限值无效：%s",
            get_name().c_str(), error.what());
        return CallbackReturn::ERROR;
    }

    // 初始化使能、失能与清错控制帧。
    enable_frame_.can_id = slave_id_;
    enable_frame_.can_dlc = 8;
    std::copy(kEnablePayload.begin(), kEnablePayload.end(), std::begin(enable_frame_.data));

    disable_frame_.can_id = slave_id_;
    disable_frame_.can_dlc = 8;
    std::copy(kDisablePayload.begin(), kDisablePayload.end(), std::begin(disable_frame_.data));

    clear_error_frame_.can_id = slave_id_;
    clear_error_frame_.can_dlc = 8;
    std::copy(
        kClearErrorPayload.begin(), kClearErrorPayload.end(), std::begin(clear_error_frame_.data));

    // 在初始化阶段一次性分配接口缓冲区，保证导出的指针地址稳定。
    state_interfaces_.clear();
    state_interfaces_.assign(kStateInterfaceCount, 0.0);

    command_interfaces_.clear();
    command_interfaces_.assign(kCommandInterfaceCount, 0.0);

    RCLCPP_INFO(
        *get_logger(),
        "DM 电机 %s 初始化完成：slave=0x%X master=0x%X direction=%+.0f "
        "gear_ratio=%g zero_offset_rad=%g continuous=%d",
        get_name().c_str(), slave_id_, master_id_, direction_, gear_ratio_,
        zero_offset_rad_, static_cast<int>(position_continuous_));
    RCLCPP_INFO(
        *get_logger(),
        "DM 电机 %s 限值：p=±%g v=±%g t=±%g max_kp=%g max_kd=%g temp_limit(mos/rotor)=%g/%g",
        get_name().c_str(), limits_.max_position, limits_.max_velocity, limits_.max_torque,
        limits_.max_kp, limits_.max_kd, max_mos_temperature_, max_rotor_temperature_);

    return CallbackReturn::SUCCESS;
}

CanReadResult DMMotor::read(const struct can_frame & frame)
{
    if (state_interfaces_.size() < kStateInterfaceCount) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM 电机 %s 状态接口未正确初始化", get_name().c_str());
        return CanReadResult::ERROR;
    }

    if (frame.can_id != master_id_) {
        return CanReadResult::NOT_FOR_ME;
    }
    if (frame.can_dlc != 8) {
        return CanReadResult::ERROR;
    }

    RawMotorFeedback feedback{};
    feedback.id = frame.data[0] & 0x0F;
    if (feedback.id != (slave_id_ & 0x0F)) {
        return CanReadResult::NOT_FOR_ME;
    }

    // 反馈帧 data[0] 高 4 位为 ERR、低 4 位为 slave_id & 0x0F；因上装固件待机与失能态码
    // 尚未全量标定，使能状态暂由 write() 记录的 commanded_enable_ 给出，过温保护仍走下方温度分支。
    feedback.position_fdb = (frame.data[1] << 8) | frame.data[2];
    feedback.speed_fdb = (frame.data[3] << 4) | (frame.data[4] >> 4);
    feedback.torque_fdb = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
    feedback.tem_mos = frame.data[6];
    feedback.tem_rotor = frame.data[7];

    const double motor_position =
        uint_to_float(feedback.position_fdb, limits_.min_position, limits_.max_position, 16);
    const double motor_velocity =
        uint_to_float(feedback.speed_fdb, limits_.min_velocity, limits_.max_velocity, 12);
    const double motor_effort =
        uint_to_float(feedback.torque_fdb, limits_.min_torque, limits_.max_torque, 12);
    const double tem_mos = static_cast<double>(feedback.tem_mos);
    const double tem_rotor = static_cast<double>(feedback.tem_rotor);

    const MotorStatus status = commanded_enable_.load()
        ? MotorStatus::OK_ENABLE
        : MotorStatus::ERR_DISABLE;

    // 过温保护。
    MotorStatus effective_status = status;
    if (tem_mos >= max_mos_temperature_) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 2000,
            "DM 电机 %s MOS 温度过高：%.1f >= %.1f，正在使电机失能",
            get_name().c_str(), tem_mos, max_mos_temperature_);
        over_temperature_ = true;
        effective_status = MotorStatus::ERR_MOS_OVERTEMP;
    } else if (tem_rotor >= max_rotor_temperature_) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 2000,
            "DM 电机 %s 线圈温度过高：%.1f >= %.1f，正在使电机失能",
            get_name().c_str(), tem_rotor, max_rotor_temperature_);
        over_temperature_ = true;
        effective_status = MotorStatus::ERR_COIL_OVERTEMP;
    } else {
        over_temperature_ = false;
    }

    const double error_label = static_cast<double>(effective_status);
    // 零偏在电机侧。速度与力矩的比例互为倒数，保持两侧功率一致。
    const double signed_ratio = direction_ * gear_ratio_;
    state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)] =
        (motor_position - zero_offset_rad_) / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)] =
        motor_velocity / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)] =
        motor_effort * signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_MOS)] = tem_mos;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_ROTOR)] = tem_rotor;
    state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)] = error_label;

    if (effective_status == MotorStatus::OK_ENABLE) {
        enabled_.store(true);
        error_occurred_ = false;
    } else {
        enabled_.store(false);
        if (effective_status != MotorStatus::ERR_DISABLE) {
            error_occurred_ = true;
            RCLCPP_WARN_THROTTLE(
                *get_logger(), *get_clock(), 2000,
                "DM 电机 %s 发生错误，错误码：0x%X (%s)",
                get_name().c_str(), static_cast<int>(effective_status),
                status_name(effective_status));
        } else {
            error_occurred_ = false;
        }
    }

    return CanReadResult::SUCCESS;
}

CanWriteResult DMMotor::write(std::unordered_map<uint32_t, struct can_frame> & frames)
{
    if (command_interfaces_.size() < kCommandInterfaceCount) {
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM 电机 %s 命令接口未正确初始化", get_name().c_str());
        return CanWriteResult::ERROR;
    }

    if (over_temperature_) {
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM 电机 %s 温度过高，正在发送失能帧", get_name().c_str());
        return CanWriteResult::SUCCESS;
    }

    const double enable = command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)];
    // 仅在 enable 严格等于 1.0 时使能，0 或其他无效值均按失能处理。
    // 记录使能意图，供 read() 配合过温保护推导 error_label（待机/失能态码尚未全量标定）。
    const bool prev_enable = commanded_enable_.load();
    commanded_enable_.store(enable == 1.0);
    if (enable != 1.0) {
        enable_clear_pending_ = 0;
        enable_frame_pending_ = false;
        // 失能态下若存在历史硬件故障码，交替发送清错帧(0xFB)与失能帧(0xFD)，
        // 使瞬态故障消失后能回到 ERR_DISABLE(0)，避免死锁；安全锁存由上层代次保证。
        if (error_occurred_) {
            clear_error_toggle_ = !clear_error_toggle_;
            frames.insert_or_assign(
                clear_error_frame_.can_id,
                clear_error_toggle_ ? clear_error_frame_ : disable_frame_);
        } else {
            clear_error_toggle_ = false;
            frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        }
        return CanWriteResult::SUCCESS;
    }
    // 失能→使能跃迁：先发数帧清错帧(0xFB)再进使能流程。实车固件掉线保护会锁存
    // 故障态（反馈 ERR=D，LED 红闪），该状态下使能帧/MIT 帧均无效，唯一恢复路径
    // 是清错帧（worklog A-21 实测）；对健康电机清错帧为空操作，无副作用。
    if (!prev_enable) {
        enable_clear_pending_ = 4;
        enable_frame_pending_ = true;
    }
    if (error_occurred_) {
        frames.insert_or_assign(clear_error_frame_.can_id, clear_error_frame_);
        return CanWriteResult::SUCCESS;
    }
    if (enable_clear_pending_ > 0) {
        --enable_clear_pending_;
        frames.insert_or_assign(clear_error_frame_.can_id, clear_error_frame_);
        return CanWriteResult::SUCCESS;
    }
    clear_error_toggle_ = false;
    // 清错等待期占用过的周期里 read() 已按使能意图把 enabled_ 置位，若无此标志
    // 使能帧会被跳过，而该固件使能需要使能帧后跟随 MIT 帧才生效。
    if (enable_frame_pending_) {
        enable_frame_pending_ = false;
        frames.insert_or_assign(enable_frame_.can_id, enable_frame_);
        return CanWriteResult::SUCCESS;
    }
    if (!enabled_.load()) {
        frames.insert_or_assign(enable_frame_.can_id, enable_frame_);
        return CanWriteResult::SUCCESS;
    }

    const auto command = [this](CommandIndex index) {
        return command_interfaces_[static_cast<std::size_t>(index)];
    };
    double joint_position = command(CommandIndex::POSITION);
    const double joint_velocity = command(CommandIndex::VELOCITY);
    const double joint_effort = command(CommandIndex::TORQUE);
    const double joint_kp = command(CommandIndex::KP);
    const double joint_kd = command(CommandIndex::KD);
    if (!std::isfinite(joint_position) || !std::isfinite(joint_velocity) ||
        !std::isfinite(joint_effort) || !std::isfinite(joint_kp) || !std::isfinite(joint_kd)) {
        return CanWriteResult::ERROR;
    }

    const double signed_ratio = direction_ * gear_ratio_;
    double motor_position = 0.0;
    // 等待使能或纯力矩控制时保留空位置字段。有位置增益时，关节零位仍须加零偏。
    if (joint_kp > 0.0 || joint_position != 0.0) {
        if (position_continuous_) {
            const double current = state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)];
            joint_position = current + std::remainder(joint_position - current, 2.0 * M_PI);
        }
        motor_position = zero_offset_rad_ + signed_ratio * joint_position;
    }
    const double motor_velocity = signed_ratio * joint_velocity;
    const double motor_effort = joint_effort / signed_ratio;
    // MIT 在电机侧计算误差与力矩，两个增益都需要除以速比平方。
    const double ratio_squared = gear_ratio_ * gear_ratio_;
    const double motor_kp = joint_kp / ratio_squared;
    const double motor_kd = joint_kd / ratio_squared;

    const auto position_int =
        float_to_uint(motor_position, limits_.min_position, limits_.max_position, 16);
    const auto velocity_int =
        float_to_uint(motor_velocity, limits_.min_velocity, limits_.max_velocity, 12);
    const auto torque_int =
        float_to_uint(motor_effort, limits_.min_torque, limits_.max_torque, 12);
    const auto kp_int = float_to_uint(motor_kp, 0.0f, limits_.max_kp, 12);
    const auto kd_int = float_to_uint(motor_kd, 0.0f, limits_.max_kd, 12);

    // 打包 MIT 控制帧。
    can_frame frame{};
    frame.can_id = slave_id_;
    frame.can_dlc = 8;

    frame.data[0] = position_int >> 8;
    frame.data[1] = position_int & 0xFF;
    frame.data[2] = velocity_int >> 4;
    frame.data[3] = ((velocity_int & 0x0F) << 4) | (kp_int >> 8);
    frame.data[4] = kp_int & 0xFF;
    frame.data[5] = kd_int >> 4;
    frame.data[6] = ((kd_int & 0x0F) << 4) | (torque_int >> 8);
    frame.data[7] = torque_int & 0xFF;

    frames.insert_or_assign(frame.can_id, frame);

    return CanWriteResult::SUCCESS;
}

std::vector<can_frame> DMMotor::get_disable_frames()
{
    return {disable_frame_};
}

std::vector<std::uint32_t> DMMotor::get_receive_can_ids() const
{
    return {master_id_};
}

CallbackReturn DMMotor::on_configure(std::vector<can_frame> &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_activate(std::vector<can_frame> &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_deactivate(std::vector<can_frame> & frames)
{
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_cleanup(std::vector<can_frame> & frames)
{
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_shutdown(std::vector<can_frame> & frames)
{
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DMMotor::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    if (state_interfaces_.size() < kStateInterfaceCount) {
        RCLCPP_ERROR(
            *get_logger(), "DM 电机 %s 状态接口缓冲区无效：%zu",
            get_name().c_str(), state_interfaces_.size());
        return state_interfaces;
    }

    state_interfaces.reserve(kStateInterfaceCount);
    state_interfaces.emplace_back(
        get_name(), "position", &state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)]);
    state_interfaces.emplace_back(
        get_name(), "velocity", &state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)]);
    state_interfaces.emplace_back(
        get_name(), "effort", &state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)]);
    state_interfaces.emplace_back(
        get_name(), "temperature",
        &state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_MOS)]);
    state_interfaces.emplace_back(
        get_name(), "temperature_rotor",
        &state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_ROTOR)]);
    state_interfaces.emplace_back(
        get_name(), "error_label", &state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)]);

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DMMotor::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    if (command_interfaces_.size() < kCommandInterfaceCount) {
        RCLCPP_ERROR(
            *get_logger(), "DM 电机 %s 命令接口缓冲区无效：%zu",
            get_name().c_str(), command_interfaces_.size());
        return command_interfaces;
    }

    command_interfaces.reserve(kCommandInterfaceCount);
    command_interfaces.emplace_back(
        get_name(), "position",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::POSITION)]);
    command_interfaces.emplace_back(
        get_name(), "velocity",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::VELOCITY)]);
    command_interfaces.emplace_back(
        get_name(), "effort",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::TORQUE)]);
    command_interfaces.emplace_back(
        get_name(), "kp", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KP)]);
    command_interfaces.emplace_back(
        get_name(), "kd", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KD)]);
    command_interfaces.emplace_back(
        get_name(), "enable",
        &command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)]);

    return command_interfaces;
}

}  // namespace engibot_hardware
