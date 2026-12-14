#ifndef ENGIBOT_ARM_CONTROLLER_INTERFACE__ARM_REFERENCE_HPP_
#define ENGIBOT_ARM_CONTROLLER_INTERFACE__ARM_REFERENCE_HPP_

#include <cstddef>

namespace engibot_arm_controller {

inline constexpr std::size_t ArmDof = 6;

// 正常序号为非负整数。MIT 用负值请求 Motion 从实测位置重新同步。
inline constexpr double sync_reference_sequence = -1.0;
inline constexpr double max_reference_sequence = 9007199254740991.0;  // 2^53 - 1

}  // namespace engibot_arm_controller

#endif  // ENGIBOT_ARM_CONTROLLER_INTERFACE__ARM_REFERENCE_HPP_
