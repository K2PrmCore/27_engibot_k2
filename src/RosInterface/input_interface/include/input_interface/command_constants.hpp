#ifndef INPUT_INTERFACE__COMMAND_CONSTANTS_HPP_
#define INPUT_INTERFACE__COMMAND_CONSTANTS_HPP_

#include <cstdint>

namespace input_interface::command_constants
{

// OperatorCommand.arm_mode operator-intent codes.
// OperatorCommand.msg holds the message constants with the same values, and
// operator_command checks them at compile time. They are not arm execution
// modes.
inline constexpr std::uint8_t kArmLock = 0;
inline constexpr std::uint8_t kArmGravity = 1;
inline constexpr std::uint8_t kArmTeleop = 2;
inline constexpr std::uint8_t kArmJointFollow = 3;

// Largest integer that stays exact through the chain double reference slots.
inline constexpr std::uint64_t kMaxExactInteger = 9007199254740991ULL;  // 2^53 - 1
static_assert(
    kMaxExactInteger == (std::uint64_t{1} << 53) - 1,
    "kMaxExactInteger 必须为 2^53 - 1，以保证链式 double 转换精确");

}  // namespace input_interface::command_constants

#endif  // INPUT_INTERFACE__COMMAND_CONSTANTS_HPP_
