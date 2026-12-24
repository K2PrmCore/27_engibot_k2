#ifndef ENGIBOT_HARDWARE__DEVICES__DJI_MOTOR_HPP_
#define ENGIBOT_HARDWARE__DEVICES__DJI_MOTOR_HPP_

#include "engibot_hardware/devices/can_device_interface.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace engibot_hardware
{

// 大疆 C620/C610 电调（M3508/M2006）经典 CAN 2.0 驱动。
// 底层严格遵循官方 0x200/0x1FF 拼帧与 0x201..0x208 大端反馈协议；
// 上层对齐达妙电机的 6 命令(position/velocity/effort/kp/kd/enable)与 5 状态接口，
// 通过软件 MIT 阻抗环与转子多圈解缠实现无缝复用。
class DjiMotor final : public CANDeviceInterface
{
public:
    DjiMotor() = default;
    ~DjiMotor() override = default;

    CanReadResult read(const struct can_frame & frame) override;
    CanWriteResult write(std::unordered_map<std::uint32_t, struct can_frame> & frames) override;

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
        TEMPERATURE = 3,
        ERROR = 4,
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

    static constexpr std::size_t kStateInterfaceCount = 5;
    static constexpr std::size_t kCommandInterfaceCount = 6;
    static constexpr double kErrorDisabled = 0.0;
    static constexpr double kErrorEnabled = 1.0;
    static constexpr double kErrorOvertemp = 11.0;  // 与 DM ERR_MOS_OVERTEMP (0xB) 对齐

    void pack_current(
        std::unordered_map<std::uint32_t, struct can_frame> & frames,
        std::int16_t raw_current) const;

    std::uint8_t esc_id_{1};
    std::uint32_t rx_can_id_{0x201};
    std::uint32_t tx_can_id_{0x200};
    std::size_t tx_byte_offset_{0};

    double direction_{1.0};
    double gear_ratio_{1.0};
    double internal_gear_ratio_{3591.0 / 187.0};
    double raw_current_max_{16384.0};
    double zero_offset_rad_{0.0};
    double max_velocity_{50.0};
    double max_torque_{6.337};
    double max_kp_{500.0};
    double max_kd_{5.0};
    double max_temperature_{80.0};

    bool encoder_initialized_{false};
    std::uint16_t last_ecd_{0};
    std::int64_t total_ecd_{0};
    bool over_temperature_{false};
    std::atomic<bool> enabled_{false};

    std::vector<double> state_interfaces_;
    std::vector<double> command_interfaces_;
    can_frame disable_frame_{};
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__DEVICES__DJI_MOTOR_HPP_
