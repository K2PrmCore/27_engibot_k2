#include "engibot_manager/input_mapping.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace engibot_manager
{

namespace command_constants = engibot_interfaces::command_constants;

using command_constants::kFireBurst;
using command_constants::kFirePrime;
using command_constants::kFireSingle;
using command_constants::kFireStop;
using command_constants::kModeGravity;
using command_constants::kModeHold;
using command_constants::kModeJointFollow;
using command_constants::kModeVelocity;
using command_constants::kSourceEt08;
using command_constants::kSourceGamepad;

namespace
{

constexpr double kGamepadAxisFullScale = 32767.0;
constexpr uint8_t kFireTriggerThreshold = 64;

struct Vec2
{
    double x{0.0};
    double y{0.0};
};

double normalize_stick(int16_t raw, double deadband_ratio, int stick_range)
{
    if (stick_range <= 0) {
        return 0.0;
    }
    const double range = static_cast<double>(stick_range);
    const double deadband = std::clamp(deadband_ratio, 0.0, 0.99) * range;
    const double effective_range = range - deadband;
    if (effective_range <= 0.0) {
        return 0.0;
    }
    const double value = static_cast<double>(raw);
    if (std::abs(value) <= deadband) {
        return 0.0;
    }
    if (value > 0.0) {
        return std::clamp((value - deadband) / effective_range, 0.0, 1.0);
    }
    return std::clamp((value + deadband) / effective_range, -1.0, 0.0);
}

double normalize_gamepad_axis(int16_t raw)
{
    return std::clamp(static_cast<double>(raw) / kGamepadAxisFullScale, -1.0, 1.0);
}

Vec2 normalize_gamepad_stick(int16_t raw_x, int16_t raw_y, double deadband_ratio)
{
    const double x = normalize_gamepad_axis(raw_x);
    const double y = normalize_gamepad_axis(raw_y);
    const double magnitude = std::hypot(x, y);
    const double deadband = std::clamp(deadband_ratio, 0.0, 0.99);
    if (magnitude <= deadband || magnitude <= 0.0) {
        return Vec2{0.0, 0.0};
    }
    const double scaled = std::min(1.0, (magnitude - deadband) / (1.0 - deadband));
    return Vec2{x / magnitude * scaled, y / magnitude * scaled};
}

// ---------------------- 输入源共享场景 / 模式 / 摇杆表 ----------------------
// 档位编码（kSwitchLow/High/Center）在 input_mapping.hpp 定义，ET08 与 Gamepad 共用。
// 改档位含义、摇杆去向、轴对应或加模式（如预留 Shoot）时只维护这里及 MappingConfig。

// (a) SC 档位 -> 机构场景。
enum class InputScene : uint8_t
{
    Chassis,
    Arm,
    Gantry,
    Shoot,
};

struct InputScSceneRow
{
    uint8_t sc;
    InputScene scene;
};

constexpr std::array<InputScSceneRow, 4> kInputScScenes{{
    {kSwitchLow, InputScene::Chassis},    // SC=1 底盘模式
    {kSwitchHigh, InputScene::Arm},       // SC=2 Arm 模式
    {kSwitchCenter, InputScene::Gantry},  // SC=3 Gantry 模式
    {kVirtualScShoot, InputScene::Shoot}, // 虚拟 SC=4 Shoot 模式（仅 Gamepad）
}};

// (e) 各场景的未选中机构默认模式（Arm/Gantry/Gimbal/Shooter 默认 HOLD；
// Swerve 在有效场景下保持 VELOCITY，SA=2/交接阻断时输出零 twist 以保持使能）。
struct InputSceneModesRow
{
    InputScene scene;
    uint8_t swerve_mode;
    uint8_t gimbal_mode;
    uint8_t arm_mode;
    uint8_t gantry_mode;
    uint8_t shooter_mode;
};

constexpr std::array<InputSceneModesRow, 4> kInputSceneModes{{
    {InputScene::Chassis, kModeVelocity, kModeHold, kModeHold, kModeHold, kModeHold},
    {InputScene::Arm, kModeVelocity, kModeHold, kModeHold, kModeHold, kModeHold},
    {InputScene::Gantry, kModeVelocity, kModeHold, kModeHold, kModeHold, kModeHold},
    {InputScene::Shoot, kModeVelocity, kModeHold, kModeHold, kModeHold, kModeVelocity},
}};

// (b) SC 场景 + SB 档位 -> Arm 模式。当前只有 Arm 场景消费 SB；SC=1/3 取场景默认 Hold。
// 未来其他机构由 SB 选模式时，可沿用相同 (scene, sb) 行结构扩展对应表。
struct InputSbArmModeRow
{
    InputScene scene;
    uint8_t sb;
    uint8_t arm_mode;
};

constexpr std::array<InputSbArmModeRow, 3> kInputSbArmModes{{
    {InputScene::Arm, kSwitchLow, kModeHold},                // SB=1 MIN/UP -> Hold
    {InputScene::Arm, kSwitchHigh, kModeJointFollow},        // SB=2 MAX/DOWN -> JointFollow
    {InputScene::Arm, kSwitchCenter, kModeGravity},          // SB=3 CENTER -> Gravity
    // 预留：其他场景/机构的 SB 模式行
}};

// (c) SC 场景 + SA 档位 -> 摇杆去向与该去向对应的 Gantry 模式；未知组合回退 Idle。
struct InputStickRouteRow
{
    InputScene scene;
    uint8_t sa;
    InputStickDestination destination;
    uint8_t gantry_mode;
};

constexpr std::array<InputStickRouteRow, 8> kInputStickRoutes{{
    // SC=1 底盘模式：SA 忽略，两摇杆始终给底盘
    {InputScene::Chassis, kSwitchLow, InputStickDestination::Chassis, kModeHold},
    {InputScene::Chassis, kSwitchHigh, InputStickDestination::Chassis, kModeHold},
    // SC=2 Arm 模式：SA=1 两摇杆给底盘；SA=2 两摇杆空闲
    {InputScene::Arm, kSwitchLow, InputStickDestination::Chassis, kModeHold},
    {InputScene::Arm, kSwitchHigh, InputStickDestination::Idle, kModeHold},
    // SC=3 Gantry 模式：SA=1 两摇杆给底盘；SA=2 右杆给龙门两轴速度
    {InputScene::Gantry, kSwitchLow, InputStickDestination::Chassis, kModeHold},
    {InputScene::Gantry, kSwitchHigh, InputStickDestination::GantryVelocity, kModeVelocity},
    // 虚拟 SC=4 Shoot 模式：SA=1 左杆底盘平移+右杆发射瞄准；SA=2 仅右杆发射瞄准
    {InputScene::Shoot, kSwitchLow, InputStickDestination::ShooterMoveAndAim, kModeHold},
    {InputScene::Shoot, kSwitchHigh, InputStickDestination::ShooterAim, kModeHold},
}};

// 归一化后的四轴值；ET08 使用线性死区、Gamepad 使用原有径向死区，各自在 map_* 中计算。
struct NormalizedSticks
{
    double left_x{0.0};
    double left_y{0.0};
    double right_x{0.0};
    double right_y{0.0};
};

// (d) 摇杆轴 -> 物理量、该输入源的符号与量程绑定表。
struct InputStickBinding
{
    InputStickDestination destination;
    double NormalizedSticks::* axis;
    double OperatorOutput::* output;
    double StickCalibration::* sign;
    double StickCalibration::* limit;
};

constexpr std::array<InputStickBinding, 11> kInputStickBindings{{
    // Chassis: 左杆 Y -> chassis_vx、左杆 X -> chassis_vy、右杆 X -> chassis_wz；右杆 Y 空闲。
    {InputStickDestination::Chassis, &NormalizedSticks::left_y,
     &OperatorOutput::chassis_vx, &StickCalibration::chassis_vx_sign,
     &StickCalibration::chassis_max_vx},
    {InputStickDestination::Chassis, &NormalizedSticks::left_x,
     &OperatorOutput::chassis_vy, &StickCalibration::chassis_vy_sign,
     &StickCalibration::chassis_max_vy},
    {InputStickDestination::Chassis, &NormalizedSticks::right_x,
     &OperatorOutput::chassis_wz, &StickCalibration::chassis_wz_sign,
     &StickCalibration::chassis_max_wz},
    // GantryVelocity: 右杆 Y -> gantry_vx、右杆 X -> gantry_vy；左杆空闲。
    {InputStickDestination::GantryVelocity, &NormalizedSticks::right_y,
     &OperatorOutput::gantry_vx, &StickCalibration::gantry_vx_sign,
     &StickCalibration::gantry_max_vx},
    {InputStickDestination::GantryVelocity, &NormalizedSticks::right_x,
     &OperatorOutput::gantry_vy, &StickCalibration::gantry_vy_sign,
     &StickCalibration::gantry_max_vy},
    // ShooterMoveAndAim: 左杆底盘平移 + 右杆发射头 pitch/yaw。
    {InputStickDestination::ShooterMoveAndAim, &NormalizedSticks::left_y,
     &OperatorOutput::chassis_vx, &StickCalibration::chassis_vx_sign,
     &StickCalibration::chassis_max_vx},
    {InputStickDestination::ShooterMoveAndAim, &NormalizedSticks::left_x,
     &OperatorOutput::chassis_vy, &StickCalibration::chassis_vy_sign,
     &StickCalibration::chassis_max_vy},
    {InputStickDestination::ShooterMoveAndAim, &NormalizedSticks::right_y,
     &OperatorOutput::shooter_pitch_rate, &StickCalibration::shooter_pitch_sign,
     &StickCalibration::shooter_max_pitch_rate},
    {InputStickDestination::ShooterMoveAndAim, &NormalizedSticks::right_x,
     &OperatorOutput::shooter_yaw_rate, &StickCalibration::shooter_yaw_sign,
     &StickCalibration::shooter_max_yaw_rate},
    // ShooterAim: 仅右杆发射头 pitch/yaw，底盘保持零速度。
    {InputStickDestination::ShooterAim, &NormalizedSticks::right_y,
     &OperatorOutput::shooter_pitch_rate, &StickCalibration::shooter_pitch_sign,
     &StickCalibration::shooter_max_pitch_rate},
    {InputStickDestination::ShooterAim, &NormalizedSticks::right_x,
     &OperatorOutput::shooter_yaw_rate, &StickCalibration::shooter_yaw_sign,
     &StickCalibration::shooter_max_yaw_rate},
}};

// ---------------------- Gamepad 虚拟开关按钮表 ----------------------
// 按钮位与 engibot_input/gamepad_protocol.hpp::gamepad_button 一致；虚拟开关只在
// ManagerCore 的 armed 在线会话中按上升沿应用，未武装/撤销/断线时重置为默认。
struct GamepadScButtonRow
{
    uint16_t button;
    uint8_t sc;
};

// Dpad Left -> SC=1 底盘；Dpad Up -> SC=2 Arm；Dpad Right -> SC=3 Gantry；Dpad Down -> SC=4 Shoot。
constexpr std::array<GamepadScButtonRow, 4> kGamepadScButtons{{
    {gamepad_buttons::kDpadLeft, kVirtualScChassis},
    {gamepad_buttons::kDpadUp, kVirtualScArm},
    {gamepad_buttons::kDpadRight, kVirtualScGantry},
    {gamepad_buttons::kDpadDown, kVirtualScShoot},
}};

struct GamepadSaToggleRow
{
    uint16_t button;
    uint8_t from;
    uint8_t to;
};

// X 面键上升沿在 SA=1（给底盘）与 SA=2（不给底盘）之间切换（SC=4 重力柔顺中改为撤销）。
constexpr std::array<GamepadSaToggleRow, 2> kGamepadSaToggles{{
    {gamepad_buttons::kX, kVirtualSaChassis, kVirtualSaNoChassis},
    {gamepad_buttons::kX, kVirtualSaNoChassis, kVirtualSaChassis},
}};

struct GamepadSbCycleRow
{
    uint16_t button;
    uint8_t from;
    uint8_t to;
};

// Y 面键上升沿在 SC=2 下循环 Arm 模式：Hold(1) -> Gravity(3) -> JointFollow(2) -> Hold(1)。
constexpr std::array<GamepadSbCycleRow, 3> kGamepadSbCycles{{
    {gamepad_buttons::kY, kVirtualSbHold, kVirtualSbGravity},
    {gamepad_buttons::kY, kVirtualSbGravity, kVirtualSbJointFollow},
    {gamepad_buttons::kY, kVirtualSbJointFollow, kVirtualSbHold},
}};

bool lookup_scene(uint8_t sc, InputScene & scene)
{
    for (const auto & row : kInputScScenes) {
        if (row.sc == sc) {
            scene = row.scene;
            return true;
        }
    }
    return false;
}

const InputSceneModesRow * lookup_scene_modes(InputScene scene)
{
    for (const auto & row : kInputSceneModes) {
        if (row.scene == scene) {
            return &row;
        }
    }
    return nullptr;
}

uint8_t lookup_arm_mode(InputScene scene, uint8_t sb, uint8_t default_mode)
{
    for (const auto & row : kInputSbArmModes) {
        if (row.scene == scene && row.sb == sb) {
            return row.arm_mode;
        }
    }
    return default_mode;
}

const InputStickRouteRow * lookup_stick_route(InputScene scene, uint8_t sa)
{
    for (const auto & row : kInputStickRoutes) {
        if (row.scene == scene && row.sa == sa) {
            return &row;
        }
    }
    return nullptr;
}

void apply_stick_bindings(
    InputStickDestination destination, const NormalizedSticks & sticks,
    const StickCalibration & calibration, OperatorOutput & out)
{
    for (const auto & binding : kInputStickBindings) {
        if (binding.destination != destination) {
            continue;
        }
        const double normalized = sticks.*(binding.axis);
        out.*(binding.output) =
            calibration.*(binding.sign) * normalized * calibration.*(binding.limit);
    }
}

bool rising_edge(uint16_t previous_buttons, uint16_t current_buttons, uint16_t mask)
{
    return (current_buttons & mask) != 0U && (previous_buttons & mask) == 0U;
}

OperatorOutput map_input_scene(
    const std::string & source, uint8_t sc, uint8_t sa, uint8_t sb,
    const NormalizedSticks & sticks, const StickCalibration & calibration,
    bool zero_motion, bool handover_blocked)
{
    OperatorOutput out = neutral_output(source);
    InputScene scene{};
    if (!lookup_scene(sc, scene)) {
        // SC 非 1/2/3（正常解码/虚拟状态不会出现）：无法确定场景时全部模式保持 DISABLED。
        return out;
    }
    const InputSceneModesRow * scene_modes = lookup_scene_modes(scene);
    if (scene_modes == nullptr) {
        return out;
    }
    out.swerve_mode = scene_modes->swerve_mode;
    out.gimbal_mode = scene_modes->gimbal_mode;
    out.arm_mode = lookup_arm_mode(scene, sb, scene_modes->arm_mode);
    out.gantry_mode = scene_modes->gantry_mode;
    out.shooter_mode = scene_modes->shooter_mode;

    if (handover_blocked) {
        // 摇杆去向切换尚未回中：保留各机构场景默认模式（Swerve 仍为 VELOCITY、Arm 按 SB、
        // Gantry 为 Hold），不写任何摇杆物理量，直到 ManagerCore 收到回中帧清除门控。
        return out;
    }
    const InputStickRouteRow * route = lookup_stick_route(scene, sa);
    if (route == nullptr) {
        return out;
    }
    out.gantry_mode = route->gantry_mode;
    if (zero_motion) {
        // Gamepad idle 只清零物理量，保留场景模式（含 Gantry Velocity）；ET08 不传 zero_motion。
        return out;
    }
    apply_stick_bindings(route->destination, sticks, calibration, out);
    return out;
}

}  // namespace

InputStickDestination input_stick_destination(uint8_t sc, uint8_t sa)
{
    InputScene scene{};
    if (!lookup_scene(sc, scene)) {
        return InputStickDestination::Idle;
    }
    const InputStickRouteRow * route = lookup_stick_route(scene, sa);
    return route != nullptr ? route->destination : InputStickDestination::Idle;
}

GamepadVirtualSwitches apply_gamepad_virtual_switch_edges(
    const GamepadVirtualSwitches & current,
    uint16_t previous_buttons, uint16_t current_buttons)
{
    GamepadVirtualSwitches next = current;
    // 十字键防抖：仅当按压瞬间十字键恰好只有一个方向有效时才切换场景。
    // 实测拇指滑动/连按会产生对角组合（如左+上、下+右），逐方向上升沿会把场景连跳到
    // 非预期档位；对角组合不产生场景切换，干净单方向按压不受影响。
    constexpr uint16_t kDpadMask = gamepad_buttons::kDpadUp | gamepad_buttons::kDpadDown |
        gamepad_buttons::kDpadLeft | gamepad_buttons::kDpadRight;
    for (const auto & row : kGamepadScButtons) {
        if (rising_edge(previous_buttons, current_buttons, row.button) &&
            (current_buttons & kDpadMask) == row.button) {
            next.sc = row.sc;
        }
    }

    if (current.sc == kVirtualScGantry) {
        // SC=3 龙门下 Y 幂等进入发射头对接重力补偿（重力对接仅龙门场景生效），
        // X 优先撤销该模式；未处在该模式时 X 仍按原有逻辑切换 SA=1/SA=2。
        if (rising_edge(previous_buttons, current_buttons, gamepad_buttons::kY)) {
            next.shooter_gravity_armed = true;
            next.shooter_fric_armed = false;
        } else if (current.shooter_gravity_armed &&
            rising_edge(previous_buttons, current_buttons, gamepad_buttons::kX)) {
            next.shooter_gravity_armed = false;
        } else {
            for (const auto & row : kGamepadSaToggles) {
                if (rising_edge(previous_buttons, current_buttons, row.button) &&
                    current.sa == row.from) {
                    next.sa = row.to;
                    break;
                }
            }
        }
    } else {
        // SC=1/2/4 下 X 仍可切换 SA；仅 SC=2 Arm 用 Y/SB 循环档位。
        // 发射场景不再触发重力对接（已移至龙门场景）。
        for (const auto & row : kGamepadSaToggles) {
            if (rising_edge(previous_buttons, current_buttons, row.button) &&
                current.sa == row.from) {
                next.sa = row.to;
                break;
            }
        }
        if (current.sc == kVirtualScArm) {
            for (const auto & row : kGamepadSbCycles) {
                if (rising_edge(previous_buttons, current_buttons, row.button) &&
                    current.sb == row.from) {
                    next.sb = row.to;
                    break;
                }
            }
        }
    }

    // 重力对接仅龙门场景生效：离开龙门场景自动撤销。
    if (next.sc != kVirtualScGantry) {
        next.shooter_gravity_armed = false;
    }

    if (next.sc != kVirtualScShoot || next.shooter_gravity_armed) {
        next.shooter_fric_armed = false;
    } else if (current.sc == kVirtualScShoot &&
        rising_edge(previous_buttons, current_buttons, gamepad_buttons::kLeftShoulder)) {
        next.shooter_fric_armed = !next.shooter_fric_armed;
    }
    return next;
}

OperatorOutput neutral_output(const std::string & source)
{
    OperatorOutput out;
    out.source = source;
    return out;
}

bool stick_active(int16_t raw, const MappingConfig & config)
{
    return std::abs(static_cast<double>(raw)) >
        config.deadband * static_cast<double>(config.rocker_range);
}

bool sticks_neutral(const InputStateRaw & raw, const MappingConfig & config)
{
    return !stick_active(raw.right_stick_x, config) &&
        !stick_active(raw.right_stick_y, config) &&
        !stick_active(raw.left_stick_x, config) &&
        !stick_active(raw.left_stick_y, config);
}

bool gamepad_sticks_neutral(const InputStateRaw & raw, const MappingConfig & config)
{
    const Vec2 left = normalize_gamepad_stick(
        raw.left_stick_x, raw.left_stick_y, config.deadband);
    const Vec2 right = normalize_gamepad_stick(
        raw.right_stick_x, raw.right_stick_y, config.deadband);
    return left.x == 0.0 && left.y == 0.0 && right.x == 0.0 && right.y == 0.0;
}

bool gamepad_neutral(const InputStateRaw & raw, const MappingConfig & config)
{
    // 保持既有 A 回中授权规则不变：两杆径向回中、扳机为 0，且旧阻挡按键未按下。
    // X/Y/DpadLeft/Up/Right 现在是虚拟开关键，但未回中仍不接受 A 使能申请，避免授权与模式选择混按；
    // Start/Back 与旧逻辑一样不阻挡 A（仅由 gamepad_control_active 计入活动）。
    if (!gamepad_sticks_neutral(raw, config)) {
        return false;
    }
    if (raw.left_trigger != 0U || raw.right_trigger != 0U) {
        return false;
    }
    const uint16_t blocking_buttons =
        gamepad_buttons::kLeftThumb | gamepad_buttons::kRightThumb |
        gamepad_buttons::kDpadUp | gamepad_buttons::kDpadDown |
        gamepad_buttons::kDpadLeft | gamepad_buttons::kDpadRight |
        gamepad_buttons::kLeftShoulder | gamepad_buttons::kRightShoulder |
        gamepad_buttons::kX | gamepad_buttons::kY | gamepad_buttons::kB;
    return (raw.buttons & blocking_buttons) == 0U;
}

bool gamepad_control_active(const InputStateRaw & raw, const MappingConfig & config)
{
    return !gamepad_sticks_neutral(raw, config) ||
        raw.left_trigger != 0U || raw.right_trigger != 0U ||
        raw.buttons != 0U;
}

OperatorOutput map_et08(
    const InputStateRaw & raw, const MappingConfig & config,
    bool handover_blocked, bool & globally_enabled)
{
    OperatorOutput out = neutral_output(kSourceEt08);
    globally_enabled = false;
    if (!raw.is_online || raw.sd != config.sd_enable) {
        return out;
    }
    globally_enabled = true;

    const NormalizedSticks sticks{
        normalize_stick(raw.left_stick_x, config.deadband, config.rocker_range),
        normalize_stick(raw.left_stick_y, config.deadband, config.rocker_range),
        normalize_stick(raw.right_stick_x, config.deadband, config.rocker_range),
        normalize_stick(raw.right_stick_y, config.deadband, config.rocker_range)};
    return map_input_scene(
        kSourceEt08, raw.sc, raw.sa, raw.sb, sticks, config.et08,
        false, handover_blocked);
}

OperatorOutput map_gamepad(
    const InputStateRaw & raw, const MappingConfig & config,
    const GamepadVirtualSwitches & switches,
    bool zero_motion, bool handover_blocked, bool & globally_enabled)
{
    OperatorOutput out = neutral_output(kSourceGamepad);
    globally_enabled = false;
    if (!raw.is_online) {
        return out;
    }
    globally_enabled = true;

    // 保留 gamepad 原有径向死区与归一化；轴绑定/符号量程共用场景表 + config.gamepad 标定。
    const Vec2 left = normalize_gamepad_stick(
        raw.left_stick_x, raw.left_stick_y, config.deadband);
    const Vec2 right = normalize_gamepad_stick(
        raw.right_stick_x, raw.right_stick_y, config.deadband);
    const NormalizedSticks sticks{left.x, left.y, right.x, right.y};
    out = map_input_scene(
        kSourceGamepad, switches.sc, switches.sa, switches.sb,
        sticks, config.gamepad, zero_motion, handover_blocked);
    if (switches.sc == kVirtualScGantry && switches.shooter_gravity_armed) {
        // 重力补偿柔顺对接仅龙门场景生效，强制停火且清零瞄准角速度。
        out.shooter_mode = kModeGravity;
        out.shooter_fire_mode = kFireStop;
        out.shooter_pitch_rate = 0.0;
        out.shooter_yaw_rate = 0.0;
    } else if (switches.sc == kVirtualScShoot) {
        // 摩擦轮预热状态在空闲(zero_motion)期间仍保持 FIRE_PRIME，避免瞄准停手超过 0.5s 自动掉速。
        if (!switches.shooter_fric_armed) {
            out.shooter_fire_mode = kFireStop;
        } else if (!zero_motion && raw.right_trigger >= kFireTriggerThreshold) {
            out.shooter_fire_mode = kFireBurst;
        } else if (!zero_motion && (raw.buttons & gamepad_buttons::kRightShoulder) != 0U) {
            out.shooter_fire_mode = kFireSingle;
        } else {
            out.shooter_fire_mode = kFirePrime;
        }
    }
    return out;
}

}  // namespace engibot_manager
