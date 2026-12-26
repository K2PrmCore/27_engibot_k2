#ifndef ENGIBOT_HARDWARE__DEVICES__DM_MOTOR_HPP_
#define ENGIBOT_HARDWARE__DEVICES__DM_MOTOR_HPP_

#include "engibot_hardware/devices/can_device_interface.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace engibot_hardware
{

enum class MotorStatus : std::uint8_t
{
    ERR_DISABLE = 0,         ///< 电机失能
    OK_ENABLE = 1,           ///< 电机使能
    ERR_OVERVOLTAGE = 8,     ///< 电机过压
    ERR_UNDERVOLTAGE = 9,    ///< 电机欠压
    ERR_OVERCURRENT = 0xA,   ///< 电机过电流
    ERR_MOS_OVERTEMP = 0xB,  ///< 驱动板 MOS 过温
    ERR_COIL_OVERTEMP = 0xC, ///< 电机线圈过温
    ERR_COMM_LOST = 0xD,     ///< 通讯丢失
    ERR_OVERLOAD = 0xE,      ///< 过载
    ERR_CANID = 0xF,         ///< CAN ID 错误，处理的 CAN 帧并非发给当前电机
};

class DMMotor : public CANDeviceInterface
{
public:
    DMMotor() = default;
    ~DMMotor() override = default;

    CanReadResult read(const struct can_frame & frame) override;
    CanWriteResult write(std::unordered_map<uint32_t, struct can_frame> & frames) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    std::vector<std::uint32_t> get_receive_can_ids() const override;
    std::vector<can_frame> get_disable_frames() override;

protected:
    CallbackReturn on_init(const hardware_interface::ComponentInfo & info) override;
    CallbackReturn on_configure(std::vector<can_frame> & init_frames) override;
    CallbackReturn on_activate(std::vector<can_frame> & enable_frames) override;
    CallbackReturn on_deactivate(std::vector<can_frame> & disable_frames) override;
    CallbackReturn on_cleanup(std::vector<can_frame> & cleanup_frames) override;
    CallbackReturn on_shutdown(std::vector<can_frame> & shutdown_frames) override;

private:
    enum class StateIndex : std::size_t
    {
        POSITION = 0,
        VELOCITY = 1,
        TORQUE = 2,
        TEMPERATURE_MOS = 3,
        TEMPERATURE_ROTOR = 4,
        ERROR = 5,
    };

    enum class CommandIndex : std::size_t
    {
        POSITION = 0,
        VELOCITY = 1,
        KP = 2,
        KD = 3,
        TORQUE = 4,
        ENABLE = 5,
    };

    struct RawMotorFeedback
    {
        std::uint8_t id : 4;            ///< 电机载荷中的 slave_id 低 4 位
        MotorStatus err : 4;            ///< 电机状态码（0 失能，1 使能，8~E 各类故障）
        std::uint16_t position_fdb : 16; ///< 电机当前位置反馈
        std::uint16_t speed_fdb : 12;    ///< 电机当前速度反馈
        std::uint16_t torque_fdb : 12;   ///< 电机当前扭矩反馈
        std::uint16_t tem_mos : 8;       ///< 驱动板 MOS 平均温度（℃）
        std::uint16_t tem_rotor : 8;     ///< 电机内部线圈平均温度（℃）
    } __attribute__((packed));

    struct MotorLimits
    {
        float max_position;  ///< 最大位置（rad）
        float min_position;  ///< 最小位置（rad）
        float max_velocity;  ///< 最大速度（rad/s）
        float min_velocity;  ///< 最小速度（rad/s）
        float max_torque;    ///< 最大扭矩（N·m）
        float min_torque;    ///< 最小扭矩（N·m）
        float max_kp;        ///< 最大位置环比例增益
        float max_kd;        ///< 最大速度环比例增益
    };

    static constexpr std::size_t kStateInterfaceCount = 6;
    static constexpr std::size_t kCommandInterfaceCount = 6;

    static constexpr std::array<std::uint8_t, 8> kEnablePayload{
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    static constexpr std::array<std::uint8_t, 8> kDisablePayload{
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    static constexpr std::array<std::uint8_t, 8> kClearErrorPayload{
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

    static const char * status_name(MotorStatus status)
    {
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

    std::uint8_t slave_id_{0};
    std::uint32_t master_id_{0};
    MotorLimits limits_{};

    double direction_{1.0};
    double gear_ratio_{1.0};
    double zero_offset_rad_{0.0};  // 关节零位对应的电机协议角
    bool position_continuous_{false};

    // 安全温度阈值（℃）
    double max_rotor_temperature_{80.0};
    double max_mos_temperature_{80.0};
    bool over_temperature_{false};

    bool error_occurred_{false};
    bool clear_error_toggle_{false};
    // 使能跃迁时的清错等待：失能→使能沿先发 4 周期清错帧(0xFB)再发使能帧，
    // 处理固件掉线保护的 D 态锁存（worklog A-21）。
    int enable_clear_pending_{0};
    bool enable_frame_pending_{false};

    std::atomic<bool> enabled_{false};
    // 使能意图：write() 收到 enable == 1.0 时置位。因上装固件待机/失能状态码
    // 尚未全量标定，error_label 与 enabled_ 暂按该意图配合过温保护推导。
    std::atomic<bool> commanded_enable_{false};

    std::vector<double> state_interfaces_;
    std::vector<double> command_interfaces_;

    can_frame enable_frame_{};
    can_frame disable_frame_{};
    can_frame clear_error_frame_{};
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__DEVICES__DM_MOTOR_HPP_
