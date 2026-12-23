#ifndef GANTRY_MIT_CONTROLLER__GANTRY_REFERENCE_HPP_
#define GANTRY_MIT_CONTROLLER__GANTRY_REFERENCE_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller::gantry_reference
{

inline constexpr std::size_t joint_count = 2;
inline constexpr std::array<const char *, joint_count> joint_names{
    "x_joint",
    "y_joint",
};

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
    reference_sequence = joint_count * 2,
    enable_epoch,
    count,
};

template<typename JointNames>
inline std::vector<std::string> names(const JointNames & joint_names)
{
    std::vector<std::string> result;
    result.reserve(count);
    for (std::size_t joint = 0; joint < joint_count; ++joint) {
        mit::append_joint_reference_names(
            result, std::string(joint_names[joint]),
            mit::position_velocity_interface_names);
    }
    mit::append_reference_metadata(result);
    return result;
}

}  // namespace engibot_controller::gantry_reference

#endif  // GANTRY_MIT_CONTROLLER__GANTRY_REFERENCE_HPP_
