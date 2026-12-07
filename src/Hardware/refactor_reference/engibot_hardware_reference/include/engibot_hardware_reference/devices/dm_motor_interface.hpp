#ifndef ENGIBOT_HARDWARE_REFERENCE_DEVICES_DM_MOTOR_INTERFACE_HPP_
#define ENGIBOT_HARDWARE_REFERENCE_DEVICES_DM_MOTOR_INTERFACE_HPP_

#include "engibot_hardware_reference/devices/can_device_interface.hpp"

#include <atomic>


namespace engibot_hardware{

class DMMotor : public CANDeviceInterface{

public:
    DMMotor() = default;
    ~DMMotor() = default;

    CanProcessResult read(const struct can_frame& frame) override;
    hardware_interface::return_type write(std::unordered_map<uint32_t, struct can_frame>& frames) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    CallbackReturn get_receive_can_ids(std::vector<std::uint16_t>& receive_can_ids) override;
    DeviceState get_device_state() const override;
    std::vector<can_frame> get_disable_frames() override;

    virtual CallbackReturn on_init( const hardware_interface::ComponentInfo& info) override;
    virtual CallbackReturn on_configure(std::vector<can_frame>& configuration_frames) override;
    virtual CallbackReturn on_activate(std::vector<can_frame>& activation_frames) override;
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) override;
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) override;
    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) override;

protected:

    // 电机是否使能
    std::atomic<bool> enabled_{false};
    // direction
    bool direction_ = false;


private:
    struct State {
        double position{0.0};
        double velocity{0.0};
        double torque{0.0};
        double mos_temperature{0.0};
        double rotor_temperature{0.0};
        double status_code{0.0};
    };

    struct Command {
        double position{0.0};
        double velocity{0.0};
        double torque{0.0};
        double kp{0.0};
        double kd{0.0};
        double enable{0.0};
    };

    State state_;
    Command command_;

    struct MotorLimitTypeDef{
        float MaxPosition;     ///< 最大位置，单位弧度
        float MinPosition;     ///< 最小位置，单位弧度
        float MaxVelocity;     ///< 最大速度，单位弧度每秒
        float MinVelocity;     ///< 最小速度，单位弧度每秒
        float MaxTorque;       ///< 最大扭矩，单位牛米
        float MinTorque;       ///< 最小扭矩，单位牛米
        float MaxKp;           ///< 最大位置环比例增益
        float MaxKd;           ///< 最大速度环比例增益
    };

private:

    // 电机slave_id
    uint8_t slave_id_;
    // 电机master id 反馈用
    uint32_t master_id_;

    MotorLimitTypeDef limits_ = {};

    // error_occurred_ 标志位，表示电机是否出现错误
    bool error_occurred_ = false;

    // 安全温度阈值
    double max_motor_temperature_ = 80.0; // 电机线圈最高温度
    double max_mos_temperature_ = 80.0;   // MOS最高温度
    // over_temperature_ 标志位，表示电机是否过温
    bool over_temperature_ = false;

    const uint8_t Enable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};           // 使能帧，DM电机需要初始化时发送该帧才能控制
    const uint8_t Disable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};          // 失能帧
    const uint8_t ClearError_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};       // 清除错误帧


    can_frame enable_frame_ = {};
    can_frame disable_frame_ = {};
    can_frame clear_error_frame_ = {};

    std::unordered_map<std::string, std::string> params_;

private:

};

} // namespace engibot_hardware


#endif // ENGIBOT_HARDWARE_REFERENCE_DEVICES_DM_MOTOR_INTERFACE_HPP_
