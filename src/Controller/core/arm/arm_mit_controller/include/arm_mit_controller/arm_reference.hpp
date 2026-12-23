#ifndef ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_
#define ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "arm_controller_interface/arm_constants.hpp"
#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller::arm_reference
{

// 六个关节各占 position/velocity 一对槽位，随后是链式元数据槽位。
inline constexpr std::size_t position(std::size_t joint)
{
    return joint * 2;
}

inline constexpr std::size_t velocity(std::size_t joint)
{
    return joint * 2 + 1;
}

enum Slot : std::size_t
{
    reference_sequence = engibot_arm_controller::joint_count * 2,
    enable_epoch,
    execution_mode,
};

inline constexpr std::size_t count = execution_mode + 1;

// 正常序号为正整数，精确范围 1..2^53-1；-1 仅用于请求 Motion 重新同步。
inline bool decode_reference_sequence(double value, std::uint64_t & sequence)
{
    if (!(value >= 1.0 && value <= engibot_arm_controller::max_reference_sequence) ||
        value != std::trunc(value)) {
        return false;
    }
    sequence = static_cast<std::uint64_t>(value);
    return true;
}

inline constexpr const char * execution_mode_name = "execution_mode";

// 机械臂链路执行模式，与 OperatorCommand 的操作意图编码不同。
// 0 释放控制字，1 重力，2 跟踪，3 锁姿；4 及以上为非法值。
inline constexpr std::uint8_t execution_release = 0;
inline constexpr std::uint8_t execution_gravity = 1;
inline constexpr std::uint8_t execution_tracking = 2;
inline constexpr std::uint8_t execution_hold = 3;

inline std::vector<std::string> names(const std::vector<std::string> & joints)
{
    std::vector<std::string> result;
    result.reserve(count);
    for (const auto & joint : joints) {
        result.emplace_back(joint + "/position");
        result.emplace_back(joint + "/velocity");
    }
    result.emplace_back(mit::reference_sequence_interface_name);
    result.emplace_back(mit::enable_epoch_interface_name);
    result.emplace_back(execution_mode_name);
    return result;
}

}  // namespace engibot_controller::arm_reference

#endif  // ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_
