#ifndef GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_
#define GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller::gimbal_reference
{

inline constexpr std::size_t joint_count = 1;

enum Slot : std::size_t
{
    position = 0,
    velocity,
    reference_sequence,
    enable_epoch,
    count,
};

inline std::vector<std::string> names(const std::string & joint_name)
{
    std::vector<std::string> result;
    result.reserve(count);
    mit::append_joint_reference_names(
        result, joint_name, mit::position_velocity_interface_names);
    mit::append_reference_metadata(result);
    return result;
}

}  // namespace engibot_controller::gimbal_reference

#endif  // GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_
