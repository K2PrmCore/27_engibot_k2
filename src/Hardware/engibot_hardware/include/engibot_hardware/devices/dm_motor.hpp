#ifndef ENGIBOT_HARDWARE_DM_MOTOR_HPP__
#define ENGIBOT_HARDWARE_DM_MOTOR_HPP__

#include "engibot_hardware/devices/can_device_interface.hpp"


namespace engibot_hardware{

enum class MotorStatus : uint8_t{
    ERR_DISABLE = 0,                ///< 电机失能
    OK_ENABLE = 1,                  ///< 电机使能
    ERR_OVERVOLTAGE = 8,            ///< 电机过压
    ERR_UNDERVOLTAGE = 9,           ///< 电机欠压
    ERR_OVERCURRENT = 0xA,          ///< 电机过电流
    ERR_MOS_OVERTEMP = 0xB,         ///< M驱动上 MOS 过温
    ERR_COIL_OVERTEMP = 0xC,        ///< 电机线圈过温
    ERR_COMM_LOST = 0xD,            ///< 通讯丢失
    ERR_OVERLOAD = 0xE,             ///< 过载
    ERR_CANID = 0xF,                ///< CAN ID 错误，也就是说处理的CAN帧不是发给这个电机的
};

/**
 * @brief 电机反馈数据结构体
 * 
 */
struct RawMotorFeedback{
    uint8_t ID : 4;                 ///< 电机载荷里的ID slave_id
    MotorStatus ERR : 4;            ///< 电机状态码, 0：失能，1：使能，8：超压，9欠压，A：过电流，B：MOS过温，C：电机线圈过温，D：通讯丢失，E：过载
    uint16_t PositionFdb : 16;      ///< 电机当前位置反馈
    uint16_t SpeedFdb : 12;         ///< 电机当前速度反馈
    uint16_t TorqueFdb : 12;        ///< 电机当前扭矩反馈
    uint16_t TemMOS : 8;            ///< M驱动上 MOS 的平均温度，单位℃
    uint16_t TemRotor : 8;          ///< 表示电机内部线圈的平均温度，单位℃
}__attribute__((packed));

struct MotorLimits{
    float MaxPosition;              ///< 最大位置，单位弧度
    float MinPosition;              ///< 最小位置，单位弧度
    float MaxVelocity;              ///< 最大速度，单位弧度每秒
    float MinVelocity;              ///< 最小速度，单位弧度每秒
    float MaxTorque;                ///< 最大扭矩，单位牛米
    float MinTorque;                ///< 最小扭矩，单位牛米
    float MaxKp;                    ///< 最大位置环比例增益
    float MaxKd;                    ///< 最大速度环比例增益
};

enum class StateIndex : size_t{
    POSITION = 0,
    VELOCITY = 1,
    TORQUE = 2,
    TEMPERATURE_MOS = 3,
    TEMPERATURE_ROTOR = 4,
    ERROR = 5,
};

enum class CommandIndex : size_t{
    POSITION = 0,
    VELOCITY = 1,
    KP = 2,
    KD = 3,
    TORQUE = 4,
    ENABLE = 5
};


class DMMotor : public CANDeviceInterface{

public:
    DMMotor() = default;
    ~DMMotor() = default;

    CanReadResult read(const struct can_frame& frame) override;
    CanWriteResult write(std::unordered_map<uint32_t, struct can_frame>& frames) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    std::vector<std::uint32_t> get_receive_can_ids() const override;
    std::vector<can_frame> get_disable_frames() override;

    virtual CallbackReturn on_init( const hardware_interface::ComponentInfo& info) override;
    virtual CallbackReturn on_configure(std::vector<can_frame>& init_frames) override;
    virtual CallbackReturn on_activate(std::vector<can_frame>& enable_frames) override;
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) override;
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) override;
    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) override;

protected:
    std::atomic<bool> enabled_{false};
    // 使能意图：write() 收到 enable=1.0 置位。实车固件反馈帧无状态位，
    // error_label/enabled_ 由该意图推导，不再从反馈帧解读。
    std::atomic<bool> commanded_enable_{false};
    // 使能跃迁时的清错等待：失能→使能沿先发 4 周期清错帧(0xFB)再发使能帧，
    // 处理固件掉线保护的 D 态锁存（worklog A-21）。
    int enable_clear_pending_ = 0;
    bool enable_frame_pending_ = false;
    std::vector<double> state_interfaces_;
    std::vector<double> command_interfaces_;

private:
    double direction_ = 1.0;
    double gear_ratio_ = 1.0;
    double zero_offset_rad_ = 0.0;  // 关节零位对应的电机协议角
    bool position_continuous_ = false;

    size_t expected_state_interface_count_() const {
        return 6;
    }
    size_t expected_command_interface_count_() const {
        return 6;
    }

    static std::string status_name(MotorStatus status) {
        switch (status) {
            case MotorStatus::ERR_DISABLE:
                return "ERR_DISABLE";
            case MotorStatus::OK_ENABLE:
                return "OK_ENABLE";
            case MotorStatus::ERR_OVERVOLTAGE:
                return "ERR_OVERVOLTAGE";
            case MotorStatus::ERR_UNDERVOLTAGE:
                return "ERR_UNDERVOLTAGE";
            case MotorStatus::ERR_OVERCURRENT:
                return "ERR_OVERCURRENT";
            case MotorStatus::ERR_MOS_OVERTEMP:
                return "ERR_MOS_OVERTEMP";
            case MotorStatus::ERR_COIL_OVERTEMP:
                return "ERR_COIL_OVERTEMP";
            case MotorStatus::ERR_COMM_LOST:
                return "ERR_COMM_LOST";
            case MotorStatus::ERR_OVERLOAD:
                return "ERR_OVERLOAD";
            case MotorStatus::ERR_CANID:
                return "ERR_CANID";
            default:
                return "UNKNOWN_ERROR";
        }
    }


private:
    uint8_t slave_id_;
    uint32_t master_id_;
    MotorLimits limits_ = {};
    bool error_occurred_ = false;
    bool clear_error_toggle_ = false;

    // 安全温度阈值
    double max_rotor_temperature_ = 80.0; // 电机线圈最高温度
    double max_mos_temperature_ = 80.0;   // MOS最高温度
    // over_temperature_ 标志位，表示电机是否过温
    bool over_temperature_ = false;

    const uint8_t Enable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};           // 使能帧，DM电机需要初始化时发送该帧才能控制
    const uint8_t Disable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};          // 失能帧
    const uint8_t ClearError_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};       // 清除错误帧

    can_frame enable_frame_ = {};
    can_frame disable_frame_ = {};
    can_frame clear_error_frame_ = {};
};

} // namespace engibot_hardware


#endif // ENGIBOT_HARDWARE_DM_MOTOR_HPP__
