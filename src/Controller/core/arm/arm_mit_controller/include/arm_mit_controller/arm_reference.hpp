#ifndef ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_
#define ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_joint_interfaces.hpp"
#include "operator_command/operator_command.hpp"

namespace engibot_controller::arm_reference
{

inline constexpr std::size_t joint_count = 6;

// 正常序号为正整数，精确范围 1..2^53-1：MIT 用 -1 请求 Motion 从实测位置重新同步。
inline constexpr double sync_reference_sequence = -1.0;
static_assert(
    operator_command::kMaxExactInteger == 9007199254740991ULL,
    "公共精确整数上限必须为 2^53-1");
inline constexpr double max_reference_sequence =
    static_cast<double>(operator_command::kMaxExactInteger);

// 六个关节各占 position/velocity 一对槽位；执行模式属于载荷，序号与代次固定放在末尾。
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
    execution_mode = joint_count * 2,
    reference_sequence,
    enable_epoch,
    count,
};

// 正常序号为正整数，精确范围 1..2^53-1；-1 仅用于请求 Motion 重新同步。
inline bool decode_reference_sequence(double value, std::uint64_t & sequence)
{
    if (!(value >= 1.0 && value <= max_reference_sequence) ||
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
        mit::append_joint_reference_names(
            result, joint, mit::position_velocity_interface_names);
    }
    result.emplace_back(execution_mode_name);
    mit::append_reference_metadata(result);
    return result;
}

}  // namespace engibot_controller::arm_reference

#endif  // ARM_MIT_CONTROLLER__ARM_REFERENCE_HPP_
