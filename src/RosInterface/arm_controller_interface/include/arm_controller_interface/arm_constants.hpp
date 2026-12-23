#ifndef ARM_CONTROLLER_INTERFACE__ARM_CONSTANTS_HPP_
#define ARM_CONTROLLER_INTERFACE__ARM_CONSTANTS_HPP_

#include <cstddef>

namespace engibot_arm_controller {

inline constexpr std::size_t joint_count = 6;

// 正常序号为正整数，精确范围 1..2^53-1。MIT 用 -1 请求 Motion 从实测位置重新同步。
inline constexpr double sync_reference_sequence = -1.0;
inline constexpr double max_reference_sequence = 9007199254740991.0;  // 2^53 - 1

}  // namespace engibot_arm_controller

#endif  // ARM_CONTROLLER_INTERFACE__ARM_CONSTANTS_HPP_
