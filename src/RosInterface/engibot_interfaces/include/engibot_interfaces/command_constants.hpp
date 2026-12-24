#ifndef ENGIBOT_INTERFACES__COMMAND_CONSTANTS_HPP_
#define ENGIBOT_INTERFACES__COMMAND_CONSTANTS_HPP_

#include <cstdint>

#include "engibot_interfaces/msg/control_command.hpp"

namespace engibot_interfaces::command_constants
{

// 唯一一套机构模式编码；消息常量与 C++ 常量在编译期保持一致。
inline constexpr std::uint8_t kModeDisabled = 0;
inline constexpr std::uint8_t kModeHold = 1;
inline constexpr std::uint8_t kModeVelocity = 2;
inline constexpr std::uint8_t kModeGravity = 3;
inline constexpr std::uint8_t kModeTeleop = 4;
inline constexpr std::uint8_t kModeJointFollow = 5;

static_assert(kModeDisabled == engibot_interfaces::msg::ControlCommand::MODE_DISABLED,
    "MODE_DISABLED 必须与 ControlCommand.msg 一致");
static_assert(kModeHold == engibot_interfaces::msg::ControlCommand::MODE_HOLD,
    "MODE_HOLD 必须与 ControlCommand.msg 一致");
static_assert(kModeVelocity == engibot_interfaces::msg::ControlCommand::MODE_VELOCITY,
    "MODE_VELOCITY 必须与 ControlCommand.msg 一致");
static_assert(kModeGravity == engibot_interfaces::msg::ControlCommand::MODE_GRAVITY,
    "MODE_GRAVITY 必须与 ControlCommand.msg 一致");
static_assert(kModeTeleop == engibot_interfaces::msg::ControlCommand::MODE_TELEOP,
    "MODE_TELEOP 必须与 ControlCommand.msg 一致");
static_assert(kModeJointFollow == engibot_interfaces::msg::ControlCommand::MODE_JOINT_FOLLOW,
    "MODE_JOINT_FOLLOW 必须与 ControlCommand.msg 一致");

// 发射火控模式编码；消息常量与 C++ 常量在编译期保持一致。
inline constexpr std::uint8_t kFireStop = 0;
inline constexpr std::uint8_t kFirePrime = 1;
inline constexpr std::uint8_t kFireSingle = 2;
inline constexpr std::uint8_t kFireBurst = 3;

static_assert(kFireStop == engibot_interfaces::msg::ControlCommand::FIRE_STOP,
    "FIRE_STOP 必须与 ControlCommand.msg 一致");
static_assert(kFirePrime == engibot_interfaces::msg::ControlCommand::FIRE_PRIME,
    "FIRE_PRIME 必须与 ControlCommand.msg 一致");
static_assert(kFireSingle == engibot_interfaces::msg::ControlCommand::FIRE_SINGLE,
    "FIRE_SINGLE 必须与 ControlCommand.msg 一致");
static_assert(kFireBurst == engibot_interfaces::msg::ControlCommand::FIRE_BURST,
    "FIRE_BURST 必须与 ControlCommand.msg 一致");

inline constexpr const char * kSourceGamepad = "gamepad";
inline constexpr const char * kSourceEt08 = "et08";

}  // namespace engibot_interfaces::command_constants

#endif  // ENGIBOT_INTERFACES__COMMAND_CONSTANTS_HPP_
