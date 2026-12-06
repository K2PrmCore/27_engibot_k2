#include "engibot_hardware/devices/dm_motor_interface.hpp"

namespace engibot_hardware{

inline int16_t combine_bytes_to_int16(uint8_t high_byte, uint8_t low_byte) {
    return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << 8) | static_cast<uint16_t>(low_byte));
}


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

inline float loop_float_constrain(float input, float minValue, float maxValue){
    if (maxValue < minValue)
        return input; // 保持原样，因为输入的范围不合逻辑

    const float range = maxValue - minValue;

    if (range == 0.0f)
        return minValue; // 最大值和最小值相等时直接返回任一值

    float normalizedInput = input - minValue;

    normalizedInput = normalizedInput-range*int(normalizedInput/range);

    if (normalizedInput < 0)
        normalizedInput += range; // 确保结果非负

    return minValue + normalizedInput;
}

CallbackReturn DMMotor::on_init( const hardware_interface::ComponentInfo& info)
{
    params_ = info.parameters;

    // direction_ 电机反转，结构反装启用
    if(params_.find("direction") != params_.end()){
        std::string direction_str = params_.at("direction");
        if(direction_str == "true" || direction_str == "1"){
            direction_ = false;
        }else{
            direction_ = true;
        }
    }else{
        direction_ = false;
    }
    //direction log
    RCLCPP_INFO(
        *get_logger(),
        "DMMotor %s direction: %s",
        info.name.c_str(),
        direction_ ? "true" : "false"
    );
    // canid
    if(params_.find("slave_id") == params_.end()){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " missing param canid");
        return CallbackReturn::ERROR;
    }

    try{
        //stoi string to int
        slave_id_ = std::stoi(params_.at("slave_id"), nullptr, 0);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid canid: " << e.what());
        return CallbackReturn::ERROR;
    }

    if(slave_id_ > 15){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " canid out of range [0, 15], [0x00, 0x0F]: 0x" << std::hex << int(slave_id_) << std::dec);
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " canid: 0x" << std::hex << int(slave_id_) << std::dec);


    // master id
    if(params_.find("master_id") == params_.end()){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name()   << " missing param mst_id");
        return CallbackReturn::ERROR;
    }
    
    try{
        master_id_ = std::stoi(params_.at("master_id"), nullptr, 0);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid master_id: " << e.what());
        return CallbackReturn::ERROR;
    }

    if(master_id_ > 0xFF){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " master_id out of range [0, 255], [0x00, 0xFF]: 0x" << std::hex << int(master_id_) << std::dec);
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " master_id:  0x" << std::hex << int(master_id_) << std::dec);


    // limits_
    // 设置电机的限制参数
    try{
        limits_.MaxPosition = std::stof(params_.at("p_limit"));
        limits_.MinPosition = -std::stof(params_.at("p_limit"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " p_limit not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MaxVelocity = std::stof(params_.at("v_limit"));
        limits_.MinVelocity = -std::stof(params_.at("v_limit"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " v_limit not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MaxTorque = std::stof(params_.at("t_limit"));
        limits_.MinTorque = -std::stof(params_.at("t_limit"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " t_limit not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MaxKp = std::stof(params_.at("max_kp"));
        limits_.MaxKd = std::stof(params_.at("max_kd"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_kp/kd not specified or invalid");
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

    // safe temperature thresholds max_motor_temperature_ max_mos_temperature_
    if(params_.find("max_motor_temperature") != params_.end()){
        try{
            max_motor_temperature_ = std::stod(params_.at("max_motor_temperature"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid max_motor_temperature: " << e.what());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " max_motor_temperature: " << max_motor_temperature_);
    if(params_.find("max_mos_temperature") != params_.end()){
        try{
            max_mos_temperature_ = std::stod(params_.at("max_mos_temperature"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid max_mos_temperature: " << e.what());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " max_mos_temperature: " << max_mos_temperature_);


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


CanProcessResult DMMotor::read(const struct can_frame& frame){
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM motor %s state interfaces are not initialized correctly", get_name().c_str()
        );
        return CanProcessResult::ERROR;
    }

    if(frame.can_id != master_id_){
        return CanProcessResult::NOT_FOR_ME;
    }
    if(frame.can_dlc != 8){
        return CanProcessResult::NOT_FOR_ME;
    }
    MotorFeedBackTypeDef feedback = {};
    feedback.ID = frame.data[0] & 0x0F;
    if(feedback.ID != slave_id_){
        return CanProcessResult::NOT_FOR_ME;
    }

    feedback.ERR = static_cast<CANFrameProcessorError>(frame.data[0] >> 4);
    feedback.PositionFdb = (frame.data[1] << 8) | frame.data[2];
    feedback.SpeedFdb = (frame.data[3] << 4) | (frame.data[4] >> 4);
    feedback.TorqueFdb = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
    feedback.TemMOS = frame.data[6];
    feedback.TemRotor = frame.data[7];

    // double position = loop_float_constrain(uint_to_float(feedback.PositionFdb, limits_.MinPosition, limits_.MaxPosition, 16), -M_PI, M_PI);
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
    else if(tem_rotor >= max_motor_temperature_){
        RCLCPP_ERROR(*get_logger(), "DM motor %s motor temperature too high: %.1f >= %.1f, disabling motor", get_name().c_str(), tem_rotor, max_motor_temperature_);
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

    state_interfaces_[STATE_POSITION_INDEX] = position;
    state_interfaces_[STATE_VELOCITY_INDEX] = velocity;
    state_interfaces_[STATE_EFFORT_INDEX] = torque;
    state_interfaces_[STATE_TEMPERATURE_INDEX] = tem_mos;
    state_interfaces_[STATE_TEMPERATURE_ROTOR_INDEX] = tem_rotor;
    state_interfaces_[STATE_ERROR_INDEX] = error_label;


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

    return CanProcessResult::SUCCESS;
}

hardware_interface::return_type DMMotor::write(std::unordered_map<uint32_t, struct can_frame>& frames)
{
    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM motor %s command interfaces are not initialized correctly", get_name().c_str()
        );
        return hardware_interface::return_type::ERROR;
    }

    // 检查是否过温
    if(over_temperature_){
        // 发送失能帧
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DM motor " << get_name() << " is over temperature, sending disable frame");
        return hardware_interface::return_type::OK;
    }

    // 处理命令
    float position = static_cast<float>(command_interfaces_[COMMAND_MIT_POSITION_INDEX]);
    float velocity = static_cast<float>(command_interfaces_[COMMAND_MIT_VELOCITY_INDEX]);
    float torque = static_cast<float>(command_interfaces_[COMMAND_MIT_TORQUE_INDEX]);
    float kp = static_cast<float>(command_interfaces_[COMMAND_MIT_KP_INDEX]);
    float kd = static_cast<float>(command_interfaces_[COMMAND_MIT_KD_INDEX]);
    bool enable = static_cast<bool>(command_interfaces_[COMMAND_MIT_ENABLE_INDEX]);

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

    // 处理使能和失能
    if (enable && !enabled_){
        frames.insert_or_assign(enable_frame_.can_id, enable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 1000, "DM motor " << get_name() << " is not enabled, sending enable frame");
    }
    if (error_occurred_){
        frames.insert_or_assign(clear_error_frame_.can_id, clear_error_frame_);
        RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " sending clear error frame");
    }
    if (!enable){
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 1000, "DM motor " << get_name() << " sending disable frame");
    }

    return hardware_interface::return_type::OK;
}

std::vector<can_frame> DMMotor::get_disable_frames(){
    return {disable_frame_};
}

CallbackReturn DMMotor::get_target_receive_headers(std::vector<uint16_t>& headers){
    headers.clear();
    headers.push_back(static_cast<uint16_t>(master_id_));
    return CallbackReturn::SUCCESS;
}

DeviceState DMMotor::get_device_state() const{
    if(enabled_.load()){
        return DeviceState::ENABLED;
    }else{
        return DeviceState::DISABLED;
    }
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
        RCLCPP_ERROR(
            *get_logger(),
            "DM motor %s state interface buffer is invalid: %zu",
            get_name().c_str(),
            state_interfaces_.size()
        );
        return state_interfaces;
    }

    state_interfaces.reserve(expected_state_interface_count_());
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "position", &state_interfaces_[STATE_POSITION_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "velocity", &state_interfaces_[STATE_VELOCITY_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "effort", &state_interfaces_[STATE_EFFORT_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature", &state_interfaces_[STATE_TEMPERATURE_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature_rotor", &state_interfaces_[STATE_TEMPERATURE_ROTOR_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "error_label", &state_interfaces_[STATE_ERROR_INDEX]));

    return state_interfaces;

}

std::vector<hardware_interface::CommandInterface> DMMotor::export_command_interfaces(){

    std::vector<hardware_interface::CommandInterface> command_interfaces;
    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR(
            *get_logger(),
            "DM motor %s command interface buffer is invalid: %zu",
            get_name().c_str(),
            command_interfaces_.size()
        );
        return command_interfaces;
    }

    // command interface
    command_interfaces.reserve(6);
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "position", &command_interfaces_[COMMAND_MIT_POSITION_INDEX]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "velocity", &command_interfaces_[COMMAND_MIT_VELOCITY_INDEX]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "effort", &command_interfaces_[COMMAND_MIT_TORQUE_INDEX]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kp", &command_interfaces_[COMMAND_MIT_KP_INDEX]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kd", &command_interfaces_[COMMAND_MIT_KD_INDEX]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "enable", &command_interfaces_[COMMAND_MIT_ENABLE_INDEX]));

    return command_interfaces;
}

} // namespace engibot_hardware
