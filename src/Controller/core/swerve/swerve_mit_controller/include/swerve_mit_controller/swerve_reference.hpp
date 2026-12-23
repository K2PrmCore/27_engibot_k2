#ifndef SWERVE_MIT_CONTROLLER__SWERVE_REFERENCE_HPP_
#define SWERVE_MIT_CONTROLLER__SWERVE_REFERENCE_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller::swerve_reference
{

// 八个力矩槽位按配置的驱动/转向关节顺序排列（0..7），随后是
// reference_sequence（8）与 enable_epoch（9）。
inline constexpr std::size_t joint_count = 8;
// 前四个为驱动轮关节，后四个为转向关节；两组均按左前、左后、右后、右前排列。
inline constexpr std::array<const char *, joint_count> joint_names{
    "front_left_wheel2steer_joint",
    "rear_left_wheel2steer_joint",
    "rear_right_wheel2steer_joint",
    "front_right_wheel2steer_joint",
    "front_left_steer2dummy_joint",
    "rear_left_steer2dummy_joint",
    "rear_right_steer2dummy_joint",
    "front_right_steer2dummy_joint"
};
inline constexpr std::size_t effort(std::size_t joint_index)
{
    return joint_index;
}

enum Slot : std::size_t
{
    reference_sequence = joint_count,
    enable_epoch = reference_sequence + 1,
    count = enable_epoch + 1
};

template<typename JointNames>
inline std::vector<std::string> names(const JointNames & joint_names)
{
    std::vector<std::string> result;
    result.reserve(count);
    for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
        result.emplace_back(std::string(joint_names[joint_index]) + "/effort");
    }
    result.emplace_back(mit::reference_sequence_interface_name);
    result.emplace_back(mit::enable_epoch_interface_name);
    return result;
}

}  // namespace engibot_controller::swerve_reference

#endif  // SWERVE_MIT_CONTROLLER__SWERVE_REFERENCE_HPP_
