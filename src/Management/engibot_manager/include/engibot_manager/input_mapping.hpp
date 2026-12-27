#ifndef ENGIBOT_MANAGER__INPUT_MAPPING_HPP_
#define ENGIBOT_MANAGER__INPUT_MAPPING_HPP_

#include <cstdint>
#include <string>

#include "engibot_interfaces/command_constants.hpp"

namespace engibot_manager
{

// 游戏手柄 XInput 按钮位，与 engibot_input/gamepad_protocol.hpp::gamepad_button 保持一致。
namespace gamepad_buttons
{
inline constexpr std::uint16_t kDpadUp = 1U << 0;
inline constexpr std::uint16_t kDpadDown = 1U << 1;
inline constexpr std::uint16_t kDpadLeft = 1U << 2;
inline constexpr std::uint16_t kDpadRight = 1U << 3;
inline constexpr std::uint16_t kStart = 1U << 4;
inline constexpr std::uint16_t kBack = 1U << 5;
inline constexpr std::uint16_t kLeftThumb = 1U << 6;
inline constexpr std::uint16_t kRightThumb = 1U << 7;
inline constexpr std::uint16_t kLeftShoulder = 1U << 8;
inline constexpr std::uint16_t kRightShoulder = 1U << 9;
inline constexpr std::uint16_t kA = 1U << 12;
inline constexpr std::uint16_t kB = 1U << 13;
inline constexpr std::uint16_t kX = 1U << 14;
inline constexpr std::uint16_t kY = 1U << 15;
}  // namespace gamepad_buttons

// 输入源共用档位编码，与 InputState.msg 的 SWITCH_LOW/HIGH/CENTER、et08_decoder.hpp 一致：
// 1=MIN/UP/LOW、2=MAX/DOWN/HIGH、3=CENTER/MID；ET08 开关与 Gamepad 虚拟 SC/SA/SB 共用。
inline constexpr std::uint8_t kSwitchLow = 1;
inline constexpr std::uint8_t kSwitchHigh = 2;
inline constexpr std::uint8_t kSwitchCenter = 3;

// 虚拟 SC/SA/SB 语义别名（值即上面的 ET08 1/2/3 编码）。
inline constexpr std::uint8_t kVirtualScChassis = kSwitchLow;  // SC=1 底盘
inline constexpr std::uint8_t kVirtualScArm = kSwitchHigh;  // SC=2 Arm
inline constexpr std::uint8_t kVirtualScGantry = kSwitchCenter;  // SC=3 Gantry
inline constexpr std::uint8_t kVirtualScShoot = 4;               // 仅 Gamepad 虚拟 SC=4 Shoot
inline constexpr std::uint8_t kVirtualSaChassis = kSwitchLow;  // SA=1 两摇杆给底盘
inline constexpr std::uint8_t kVirtualSaNoChassis = kSwitchHigh;  // SA=2 两摇杆不给底盘
inline constexpr std::uint8_t kVirtualSbHold = kSwitchLow;  // SB=1 Hold
inline constexpr std::uint8_t kVirtualSbJointFollow = kSwitchHigh;  // SB=2 JointFollow
inline constexpr std::uint8_t kVirtualSbGravity = kSwitchCenter;  // SB=3 Gravity

// 游戏手柄用按钮上升沿锁存的虚拟 SC/SA/SB；初始默认 SC=1、SA=1、SB=1。
// 授权会话/撤销/断线/失源/换源时由 ManagerCore 重置为默认值。
struct GamepadVirtualSwitches
{
    uint8_t sc{kVirtualScChassis};
    uint8_t sa{kVirtualSaChassis};
    uint8_t sb{kVirtualSbHold};
    bool shooter_fric_armed{false};
    bool shooter_gravity_armed{false};
};

// 摇杆去向（SC 场景 + SA 档位查表结果），ET08 与 Gamepad 共用。
enum class InputStickDestination : std::uint8_t
{
    Idle,               // 两摇杆空闲（不产生机构物理量）
    Chassis,            // 两摇杆给底盘（Swerve，车体系速度）
    GantryVelocity,     // 右摇杆给龙门两轴速度
    GantryAndAim,       // ET08 SC=3 四轴：左杆 XY -> 龙门 x/y + 右杆 XY -> 发射头 pitch/yaw
    ShooterMoveAndAim,  // 左杆底盘平移 + 右杆发射头 pitch/yaw
    ShooterAim,         // 右杆发射头 pitch/yaw，底盘保持零速度
};

// 单个输入源的轴符号/量程标定；ET08 与 Gamepad 的既有习惯分别保存在 MappingConfig.et08/.gamepad。
struct StickCalibration
{
    double chassis_max_vx{3.0};
    double chassis_max_vy{3.0};
    double chassis_max_wz{2.0};
    double chassis_vx_sign{1.0};
    double chassis_vy_sign{1.0};
    double chassis_wz_sign{1.0};
    double gantry_max_vx{1.0};
    double gantry_max_vy{1.0};
    double gantry_vx_sign{1.0};
    double gantry_vy_sign{1.0};
    double shooter_max_pitch_rate{1.5};
    double shooter_max_yaw_rate{2.0};
    double shooter_pitch_sign{1.0};
    double shooter_yaw_sign{-1.0};
};

// 纯映射配置；ET08/Gamepad 的场景、模式、摇杆去向和轴绑定统一在
// input_mapping.cpp 的 kInput* / kGamepad* 表中维护，本结构只保留死区与各源标定参数。
struct MappingConfig
{
    int rocker_range{671};  // ET08 SBUS raw stick range
    double deadband{0.06};  // ET08 linear deadband 与 Gamepad radial deadband 共用比例

    StickCalibration et08{};
    StickCalibration gamepad{};

    // SD（ET08 两档，1=MIN/UP、2=MAX/DOWN）：按用户 2026-12-27 档位表 1=失能撤销、2=使能
    // （授权/撤销路径由 ManagerCore 处理）。
    uint8_t sd_enable{2};
    uint8_t sd_disable{1};

    MappingConfig()
    {
        // ET08：沿用原 ET08 映射（底盘 vx/vy 取反、wz +1、龙门 +1）。
        et08.chassis_vx_sign = -1.0;
        et08.chassis_vy_sign = -1.0;
        // 游戏手柄：沿用旧 map_gamepad 习惯（左杆 Y 正向 vx、左杆 X 反向 vy、右杆 X 正向 wz、龙门 +1）。
        gamepad.chassis_vx_sign = 1.0;
        gamepad.chassis_vy_sign = -1.0;
    }
};

struct InputStateRaw
{
    std::string source;
    bool is_online{false};
    uint64_t stream_session{0};
    uint64_t packet_sequence{0};
    uint64_t disconnect_seq{0};
    uint16_t buttons{0};
    uint8_t left_trigger{0};
    uint8_t right_trigger{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
    uint8_t sa{0};  // ET08 两档摇杆去向：1=两摇杆给底盘，2=不给底盘（SC=1 忽略）
    uint8_t sb{0};  // ET08 三档：SC=2 时选 Arm 模式 1=Hold/2=JointFollow/3=Gravity；其他 SC 忽略
    uint8_t sc{0};  // ET08 三档机构模式：1=底盘/2=Arm/3=Gantry
    uint8_t sd{0};  // ET08 两档：1=使能/2=失能撤销
};

struct OperatorOutput
{
    std::string source;
    uint8_t swerve_mode{engibot_interfaces::command_constants::kModeDisabled};
    uint8_t gimbal_mode{engibot_interfaces::command_constants::kModeDisabled};
    uint8_t arm_mode{engibot_interfaces::command_constants::kModeDisabled};
    uint8_t gantry_mode{engibot_interfaces::command_constants::kModeDisabled};
    uint8_t shooter_mode{engibot_interfaces::command_constants::kModeDisabled};
    uint8_t shooter_fire_mode{engibot_interfaces::command_constants::kFireStop};
    double chassis_vx{0.0};
    double chassis_vy{0.0};
    double chassis_wz{0.0};
    double arm_vx{0.0};
    double arm_vy{0.0};
    double arm_vz{0.0};
    double arm_wx{0.0};
    double arm_wy{0.0};
    double arm_wz{0.0};
    double gimbal_yaw_rate{0.0};
    double gantry_vx{0.0};
    double gantry_vy{0.0};
    double shooter_pitch_rate{0.0};
    double shooter_yaw_rate{0.0};
    uint64_t sequence{0};
    uint64_t authorization_generation{0};
};

OperatorOutput neutral_output(const std::string & source);
bool stick_active(int16_t raw, const MappingConfig & config);
bool sticks_neutral(const InputStateRaw & raw, const MappingConfig & config);
bool gamepad_sticks_neutral(const InputStateRaw & raw, const MappingConfig & config);
bool gamepad_neutral(const InputStateRaw & raw, const MappingConfig & config);
bool gamepad_control_active(const InputStateRaw & raw, const MappingConfig & config);

// 由通用 SC/SA 档位表查摇杆去向（ET08 使用 raw.sc/raw.sa，Gamepad 使用虚拟 SC/SA）。
InputStickDestination input_stick_destination(uint8_t sc, uint8_t sa);
// ET08 专用摇杆去向：
//   SC=2 Arm：SA=2(DOWN) -> Chassis（摇杆给底盘），SA=1(UP) -> Idle（与手柄虚拟 SA 相反）；
//   SC=3 且 SA=1(UP) + SB=2(DOWN) -> Chassis（底盘：左杆 XY 平移、右杆 X 自转）；
//   SC=3 其余 -> GantryAndAim（左杆 XY 控龙门 x/y、右杆 XY 控发射头 pitch/yaw）；
//   其他场景沿用通用 SC/SA 表。
InputStickDestination et08_stick_destination(uint8_t sc, uint8_t sa, uint8_t sb);
// 纯函数：按集中按钮表处理虚拟 SC/SA/SB 的按钮上升沿；调用方负责 online/armed/禁用门控与重置。
GamepadVirtualSwitches apply_gamepad_virtual_switch_edges(
    const GamepadVirtualSwitches & current,
    uint16_t previous_buttons, uint16_t current_buttons);

OperatorOutput map_et08(
    const InputStateRaw & raw, const MappingConfig & config,
    bool handover_blocked, bool & globally_enabled);
OperatorOutput map_gamepad(
    const InputStateRaw & raw, const MappingConfig & config,
    const GamepadVirtualSwitches & switches,
    bool zero_motion, bool handover_blocked, bool & globally_enabled);

}  // namespace engibot_manager

#endif  // ENGIBOT_MANAGER__INPUT_MAPPING_HPP_
