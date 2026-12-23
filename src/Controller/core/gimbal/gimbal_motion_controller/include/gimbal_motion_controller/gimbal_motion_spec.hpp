#ifndef GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_
#define GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "gimbal_mit_controller/gimbal_reference.hpp"

namespace engibot_controller
{

// 云台 4 槽布局：位置、速度、序号、授权代次。
struct GimbalMotionSpec
{
    struct Target
    {
        double yaw_position{0.0};
        double yaw_rate{0.0};
        bool hold{false};
    };

    struct Reference
    {
        double yaw_position{0.0};
        double yaw_rate{0.0};
    };

    using Frame = std::array<double, gimbal_reference::count>;

    static constexpr std::size_t reference_count = gimbal_reference::count;
    static constexpr std::size_t sequence_slot = gimbal_reference::reference_sequence;
    static constexpr std::size_t epoch_slot = gimbal_reference::enable_epoch;
    static constexpr operator_command::Channel channel =
        operator_command::Channel::Gimbal;

    static std::vector<std::string> reference_names(const std::string & joint_name)
    {
        return gimbal_reference::names(joint_name);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        frame[gimbal_reference::position] = reference.yaw_position;
        frame[gimbal_reference::velocity] = reference.yaw_rate;
    }
};

}  // namespace engibot_controller

#endif  // GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_
