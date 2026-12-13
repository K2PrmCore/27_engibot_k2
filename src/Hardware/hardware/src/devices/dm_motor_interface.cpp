#include "hardware/devices/dm_motor.hpp"

namespace engibot_hardware{


inline int float_to_uint(float x_float, float x_min, float x_max, int bits){
    /* float -> uint, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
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

    // direction_ 电机反转，结构反装启用
    if(params.find("direction") != params.end()){
        std::string direction_str = params.at("direction");
        if(direction_str == "true" || direction_str == "1"){
            direction_ = false;
        }else{
            direction_ = true;
        }
    }else{
        direction_ = false;
    }
    //direction log
    RCLCPP_INFO(*get_logger(), "DMMotor %s direction: %s", info.name.c_str(), direction_ ? "true" : "false");

    //slave_id and master_id
    try{
        const int slave_id = std::stoi(params.at("slave_id"), nullptr, 0);
        const int master_id = std::stoi(params.at("master_id"), nullptr, 0);

        if (slave_id < 0 || slave_id > 0x0F) {
            RCLCPP_ERROR(*get_logger(), "slave_id %d out of range [0, 15]", slave_id);
            return CallbackReturn::ERROR;
        }
        if (master_id < 0 || master_id > 0xFF) {
            RCLCPP_ERROR(*get_logger(), "master_id %d out of range [0, 255]", master_id);
            return CallbackReturn::ERROR;
        }
        slave_id_ = static_cast<std::uint8_t>(slave_id);
        master_id_ = static_cast<std::uint32_t>(master_id);
    }catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " slave_id or naster_id not specified or invalid");
        return CallbackReturn::ERROR;
    }

    // limits_
    // 设置电机的限制参数
    const auto read_positive_limit = [&params](const char* name) {
        const float value = std::stof(params.at(name));
        if (!std::isfinite(value) || value <= 0.0f) {
            throw std::invalid_argument(std::string(name) + " must be finite and positive");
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
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " limit not specified or invalid");
        return CallbackReturn::ERROR;
    }
    // 输出这些limit
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " limits: ");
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
        RCLCPP_ERROR(*get_logger(), "DM motor %s invalid temperature limit: %s", get_name().c_str(), e.what());
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " max_rotor_temperature: " << max_rotor_temperature_ << "/n"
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

    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " initialization complete");

    return CallbackReturn::SUCCESS;
}


CanReadResult DMMotor::read(const struct can_frame& frame){
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM motor %s state interfaces are not initialized correctly", get_name().c_str()
        );
        return CanReadResult::ERROR;
    }

    if(frame.can_id != master_id_){ return CanReadResult::NOT_FOR_ME; }
    if(frame.can_dlc != 8){ return CanReadResult::ERROR; }

    MotorFeedBackTypeDef feedback = {};
    feedback.ID = frame.data[0] & 0x0F;
    if(feedback.ID != slave_id_){ return CanReadResult::NOT_FOR_ME; }

    feedback.ERR = static_cast<CANFrameProcessorError>(frame.data[0] >> 4);
    feedback.PositionFdb = (frame.data[1] << 8) | frame.data[2];
    feedback.SpeedFdb = (frame.data[3] << 4) | (frame.data[4] >> 4);
    feedback.TorqueFdb = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
    feedback.TemMOS = frame.data[6];
    feedback.TemRotor = frame.data[7];

    double position = uint_to_float(feedback.PositionFdb, limits_.MinPosition, limits_.MaxPosition, 16);
    double velocity = uint_to_float(feedback.SpeedFdb, limits_.MinVelocity, limits_.MaxVelocity, 12);
    double torque = uint_to_float(feedback.TorqueFdb, limits_.MinTorque, limits_.MaxTorque, 12);
    double tem_mos = static_cast<double>(feedback.TemMOS);
    double tem_rotor = static_cast<double>(feedback.TemRotor);

    CANFrameProcessorError err = feedback.ERR;

    // 温度过高保护
    if(tem_mos >= max_mos_temperature_){
        RCLCPP_ERROR(*get_logger(), "DM motor %s MOS temperature too high: %.1f >= %.1f, disabling motor", get_name().c_str(), tem_mos, max_mos_temperature_);
        over_temperature_ = true;
    }
    else if(tem_rotor >= max_rotor_temperature_){
        RCLCPP_ERROR(*get_logger(), "DM motor %s motor temperature too high: %.1f >= %.1f, disabling motor", get_name().c_str(), tem_rotor, max_rotor_temperature_);
        over_temperature_ = true;
    }
    else{
        over_temperature_ = false;
    }

    double error_label = static_cast<double>(err);
    if (direction_){
        position = -position;
        velocity = -velocity;
        torque = -torque;
    }

    state_interfaces_[static_cast<std::size_t>(StateIndex::POSITION)] = position;
    state_interfaces_[static_cast<std::size_t>(StateIndex::VELOCITY)] = velocity;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TORQUE)] = torque;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_MOS)] = tem_mos;
    state_interfaces_[static_cast<std::size_t>(StateIndex::TEMPERATURE_ROTOR)] = tem_rotor;
    state_interfaces_[static_cast<std::size_t>(StateIndex::ERROR)] = error_label;

    if(err == CANFrameProcessorError::OK_ENABLE){
        enabled_.store(true);
        error_occurred_ = false;
    } else {
        if(err != CANFrameProcessorError::ERR_DISABLE){
            error_occurred_ = true;
            RCLCPP_WARN(*get_logger(), "DM motor %s error occurred, error code: %d, error name: %s", get_name().c_str(), static_cast<int>(err), can_frame_processor_error_to_string_(err).c_str());
        }
        else{
            enabled_.store(false);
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
            "DM motor %s command interfaces are not initialized correctly", get_name().c_str()
        );
        return CanWriteResult::ERROR;
    }

    // 检查是否过温
    if(over_temperature_){
        // 发送失能帧
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DM motor " << get_name() << " is over temperature, sending disable frame");
        return CanWriteResult::SUCCESS;
    }

    bool enable = static_cast<bool>(command_interfaces_[static_cast<std::size_t>(CommandIndex::ENABLE)]);
    // 处理使能和失能
    if (!enable) {
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        return CanWriteResult::SUCCESS;
    }
    if (error_occurred_) {
        frames.insert_or_assign(clear_error_frame_.can_id, clear_error_frame_);
        return CanWriteResult::SUCCESS;
    }
    if (!enabled_.load()) {
        frames.insert_or_assign(enable_frame_.can_id, enable_frame_);
        return CanWriteResult::SUCCESS;
    }

    // 处理命令
    float position = static_cast<float>(command_interfaces_[static_cast<std::size_t>(CommandIndex::POSITION)]);
    float velocity = static_cast<float>(command_interfaces_[static_cast<std::size_t>(CommandIndex::VELOCITY)]);
    float torque = static_cast<float>(command_interfaces_[static_cast<std::size_t>(CommandIndex::TORQUE)]);
    float kp = static_cast<float>(command_interfaces_[static_cast<std::size_t>(CommandIndex::KP)]);
    float kd = static_cast<float>(command_interfaces_[static_cast<std::size_t>(CommandIndex::KD)]);

    //  对所有命令进行限制
    position = std::clamp(position, limits_.MinPosition, limits_.MaxPosition);
    velocity = std::clamp(velocity, limits_.MinVelocity, limits_.MaxVelocity);
    torque = std::clamp(torque, limits_.MinTorque, limits_.MaxTorque);
    kp = std::clamp(kp, 0.0f, limits_.MaxKp);
    kd = std::clamp(kd, 0.0f, limits_.MaxKd);

    if(direction_){
        position = -position;
        velocity = -velocity;
        torque = -torque;
    }

    uint16_t position_int = float_to_uint(position, limits_.MinPosition, limits_.MaxPosition, 16);
    uint16_t velocity_int = float_to_uint(velocity, limits_.MinVelocity, limits_.MaxVelocity, 12);
    uint16_t torque_int = float_to_uint(torque, limits_.MinTorque, limits_.MaxTorque, 12);
    uint16_t kp_int = float_to_uint(kp, 0.0f, limits_.MaxKp, 12);
    uint16_t kd_int = float_to_uint(kd, 0.0f, limits_.MaxKd, 12);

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

DeviceState DMMotor::get_device_state() const {
    if (error_occurred_) {
        return DeviceState::ERROR;
    }
    return enabled_.load() ? DeviceState::ENABLED : DeviceState::DISABLED;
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
        RCLCPP_ERROR(*get_logger(), "DM motor %s state interface buffer is invalid: %zu", get_name().c_str(), state_interfaces_.size());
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
        RCLCPP_ERROR(*get_logger(), "DM motor %s command interface buffer is invalid: %zu", get_name().c_str(), command_interfaces_.size());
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
