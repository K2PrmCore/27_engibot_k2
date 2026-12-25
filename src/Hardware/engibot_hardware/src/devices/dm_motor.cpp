#include "engibot_hardware/devices/dm_motor.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace engibot_hardware{


inline uint16_t float_to_uint(double value, float minimum, float maximum, int bits){
    // 按电机协议量程限幅后，沿用原来的 float 量化和截断方式。
    const float bounded = static_cast<float>(std::clamp<double>(value, minimum, maximum));
    return static_cast<uint16_t>((bounded - minimum) * ((1 << bits) - 1) / (maximum - minimum));
}

inline float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /* uint -> float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}


CallbackReturn DMMotor::on_init( const hardware_interface::ComponentInfo& info)
{
    const auto& params = info.parameters;

    const auto read_number = [&params](const char* name, double fallback) {
        const auto it = params.find(name);
        if (it == params.end()) { return fallback; }

        const auto& text = it->second;
        char* end = nullptr;
        errno = 0;
        const double value = std::strtod(text.c_str(), &end);
        if (errno == ERANGE || end == text.c_str() || end != text.c_str() + text.size() ||
            !std::isfinite(value)) {
            throw std::invalid_argument(std::string(name) + " 必须是有限数值，实际为 '" + text + "'");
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
            const auto& value = it->second;
            if (value == "true" || value == "True" || value == "1") {
                position_continuous_ = true;
            } else if (value != "false" && value != "False" && value != "0") {
                throw std::invalid_argument("position_continuous 必须是 true 或 false");
            }
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s：%s", info.name.c_str(), error.what());
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(*get_logger(), "DM 电机 %s 参数：direction=%+.0f gear_ratio=%g zero_offset_rad=%g",
        info.name.c_str(), direction_, gear_ratio_, zero_offset_rad_);

    //slave_id and master_id
    try{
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
    }catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "电机 " << get_name() << " 的 slave_id 或 master_id 未指定或无效");
        return CallbackReturn::ERROR;
    }

    // limits_
    // 设置电机的限制参数
    const auto read_positive_limit = [&params](const char* name) {
        const float value = std::stof(params.at(name));
        if (!std::isfinite(value) || value <= 0.0f) {
            throw std::invalid_argument(std::string(name) + " 必须是有限正数");
        }
        return value;
    };
    try{
        limits_.MaxPosition = read_positive_limit("p_limit");
        limits_.MinPosition = -read_positive_limit("p_limit");
        limits_.MaxVelocity = read_positive_limit("v_limit");
        limits_.MinVelocity = -read_positive_limit("v_limit");
        limits_.MaxTorque = read_positive_limit("t_limit");
        limits_.MinTorque = -read_positive_limit("t_limit");
        limits_.MaxKp = read_positive_limit("max_kp");
        limits_.MaxKd = read_positive_limit("max_kd");
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "电机 " << get_name() << " 的限幅参数未指定或无效");
        return CallbackReturn::ERROR;
    }
    // 输出这些limit
    RCLCPP_INFO_STREAM(*get_logger(), "DM 电机 " << get_name() << " 限幅参数：");
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxPosition: " << limits_.MaxPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinPosition: " << limits_.MinPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxVelocity: " << limits_.MaxVelocity);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinVelocity: " << limits_.MinVelocity);
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxTorque: " << limits_.MaxTorque);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinTorque: " << limits_.MinTorque);
    RCLCPP_INFO_STREAM(*get_logger(), "  max_kp: " << limits_.MaxKp);
    RCLCPP_INFO_STREAM(*get_logger(), "  max_kd: " << limits_.MaxKd);

    // safe temperature thresholds max_rotor_temperature_ max_mos_temperature_
    try {
        if (const auto it = params.find("max_motor_temperature"); it != params.end()) {
            max_rotor_temperature_ = std::stod(it->second);
        }
        if (const auto it = params.find("max_mos_temperature"); it != params.end()) {
            max_mos_temperature_ = std::stod(it->second);
        }
    } catch(const std::exception & e){
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s 的温度限值无效：%s", get_name().c_str(), e.what());
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM 电机 " << get_name() << " max_rotor_temperature: " << max_rotor_temperature_ << "/n"
                                                                << " max_mos_temperature: " << max_mos_temperature_);

    // 初始化 四个特殊帧
    enable_frame_.can_id = slave_id_;
    enable_frame_.can_dlc = 8;
    std::copy(std::begin(Enable_Frame), std::end(Enable_Frame), std::begin(enable_frame_.data));

    disable_frame_.can_id = slave_id_;
    disable_frame_.can_dlc = 8;
    std::copy(std::begin(Disable_Frame), std::end(Disable_Frame), std::begin(disable_frame_.data));
    
    clear_error_frame_.can_id = slave_id_;
    clear_error_frame_.can_dlc = 8;
    std::copy(std::begin(ClearError_Frame), std::end(ClearError_Frame), std::begin(clear_error_frame_.data));

    // Allocate interfaces once in init to keep exported pointers stable.
    state_interfaces_.clear();
    state_interfaces_.assign(expected_state_interface_count_(), 0.0);

    command_interfaces_.clear();
    command_interfaces_.assign(expected_command_interface_count_(), 0.0);

    RCLCPP_INFO_STREAM(*get_logger(), "DM 电机 " << get_name() << " 初始化完成");

    return CallbackReturn::SUCCESS;
}


CanReadResult DMMotor::read(const struct can_frame& frame){
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM 电机 %s 状态接口未正确初始化", get_name().c_str()
        );
        return CanReadResult::ERROR;
    }

    if(frame.can_id != master_id_){ return CanReadResult::NOT_FOR_ME; }
    if(frame.can_dlc != 8){ return CanReadResult::ERROR; }

    RawMotorFeedback feedback = {};
    feedback.ID = frame.data[0] & 0x0F;
    if(feedback.ID != (slave_id_ & 0x0F)){ return CanReadResult::NOT_FOR_ME; }

    // 实车固件 MIT 反馈帧 data[0] 为 slave_id 回显（0x01~0x08 / 0x11~0x13），不含状态位；
    // 使能/故障状态不再从反馈帧解读，改由 write() 记录的使能意图给出，温度保护仍走下方过温分支。
    feedback.PositionFdb = (frame.data[1] << 8) | frame.data[2];
    feedback.SpeedFdb = (frame.data[3] << 4) | (frame.data[4] >> 4);
    feedback.TorqueFdb = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
    feedback.TemMOS = frame.data[6];
    feedback.TemRotor = frame.data[7];

    const double motor_position = uint_to_float(feedback.PositionFdb, limits_.MinPosition, limits_.MaxPosition, 16);
    const double motor_velocity = uint_to_float(feedback.SpeedFdb, limits_.MinVelocity, limits_.MaxVelocity, 12);
    const double motor_effort = uint_to_float(feedback.TorqueFdb, limits_.MinTorque, limits_.MaxTorque, 12);
    double tem_mos = static_cast<double>(feedback.TemMOS);
    double tem_rotor = static_cast<double>(feedback.TemRotor);

    const MotorStatus status = commanded_enable_.load()
        ? MotorStatus::OK_ENABLE
        : MotorStatus::ERR_DISABLE;

    // 温度过高保护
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

    double error_label = static_cast<double>(effective_status);
    // 零偏在电机侧。速度与力矩的比例互为倒数，保持两侧功率一致。
    const double signed_ratio = direction_ * gear_ratio_;
    state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)] =
        (motor_position - zero_offset_rad_) / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)] = motor_velocity / signed_ratio;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)] = motor_effort * signed_ratio;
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
                status_name(effective_status).c_str());
        } else {
            error_occurred_ = false;
        }
    }

    return CanReadResult::SUCCESS;
}

CanWriteResult DMMotor::write(std::unordered_map<uint32_t, struct can_frame>& frames)
{
    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM 电机 %s 命令接口未正确初始化", get_name().c_str()
        );
        return CanWriteResult::ERROR;
    }

    // 检查是否过温
    if(over_temperature_){
        // 发送失能帧
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DM 电机 " << get_name() << " 温度过高，正在发送失能帧");
        return CanWriteResult::SUCCESS;
    }

    const double enable = command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)];
    // Only exactly 1.0 enables; 0 and invalid values request disable.
    // 记录使能意图，read() 以此生成 error_label（反馈帧内无状态位）。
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

    const auto position_int = float_to_uint(motor_position, limits_.MinPosition, limits_.MaxPosition, 16);
    const auto velocity_int = float_to_uint(motor_velocity, limits_.MinVelocity, limits_.MaxVelocity, 12);
    const auto torque_int = float_to_uint(motor_effort, limits_.MinTorque, limits_.MaxTorque, 12);
    const auto kp_int = float_to_uint(motor_kp, 0.0f, limits_.MaxKp, 12);
    const auto kd_int = float_to_uint(motor_kd, 0.0f, limits_.MaxKd, 12);

    // 打包
    can_frame frame = {};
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

std::vector<can_frame> DMMotor::get_disable_frames(){
    return {disable_frame_};
}

std::vector<std::uint32_t> DMMotor::get_receive_can_ids() const {
    return {master_id_};
}

CallbackReturn DMMotor::on_configure(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}
CallbackReturn DMMotor::on_activate(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_deactivate(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_cleanup(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_shutdown(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DMMotor::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s 状态接口缓冲区无效：%zu", get_name().c_str(), state_interfaces_.size());
        return state_interfaces;
    }

    state_interfaces.reserve(expected_state_interface_count_());
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "position", &state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "velocity", &state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "effort", &state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature", &state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_MOS)]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature_rotor", &state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_ROTOR)]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "error_label", &state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)]));

    return state_interfaces;

}

std::vector<hardware_interface::CommandInterface> DMMotor::export_command_interfaces(){

    std::vector<hardware_interface::CommandInterface> command_interfaces;
    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR(*get_logger(), "DM 电机 %s 命令接口缓冲区无效：%zu", get_name().c_str(), command_interfaces_.size());
        return command_interfaces;
    }

    command_interfaces.reserve(6);
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "position", &command_interfaces_[static_cast<std::size_t>(CommandIndex::POSITION)]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "velocity", &command_interfaces_[static_cast<std::size_t>(CommandIndex::VELOCITY)]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "effort", &command_interfaces_[static_cast<std::size_t>(CommandIndex::TORQUE)]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kp", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KP)]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kd", &command_interfaces_[static_cast<std::size_t>(CommandIndex::KD)]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "enable", &command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)]));

    return command_interfaces;
}

} // namespace engibot_hardware
