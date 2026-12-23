#ifndef ARM_MOTION_CONTROLLER__ARM_MOTION_SPEC_HPP_
#define ARM_MOTION_CONTROLLER__ARM_MOTION_SPEC_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "arm_mit_controller/arm_reference.hpp"
#include "arm_motion_controller/motion_types.hpp"
#include "engibot_controller_base/motion_controller_base.hpp"

namespace engibot_controller
{

// 机械臂 15 槽布局：0-11 关节位置/速度，12 执行模式，13 序号，14 授权代次。
struct ArmMotionSpec
{
    struct Target
    {
        std::uint8_t execution_mode{arm_reference::execution_release};
        CartesianTarget cartesian{};
        bool joint_follow{false};
    };

    struct Reference
    {
        MotionOutput frame{};
        std::uint8_t execution_mode{arm_reference::execution_release};
    };

    using Frame = std::array<double, arm_reference::count>;

    static constexpr std::size_t reference_count = arm_reference::count;
    static constexpr std::size_t sequence_slot = arm_reference::reference_sequence;
    static constexpr std::size_t epoch_slot = arm_reference::enable_epoch;
    static constexpr operator_command::Channel channel =
        operator_command::Channel::Arm;

    static std::vector<std::string> reference_names(
        const std::vector<std::string> & joints)
    {
        return arm_reference::names(joints);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        for (std::size_t joint = 0; joint < arm_reference::joint_count; ++joint) {
            frame[arm_reference::position(joint)] = reference.frame.position[joint];
            frame[arm_reference::velocity(joint)] = reference.frame.velocity[joint];
        }
        frame[arm_reference::execution_mode] =
            static_cast<double>(reference.execution_mode);
    }
};

}  // namespace engibot_controller

#endif  // ARM_MOTION_CONTROLLER__ARM_MOTION_SPEC_HPP_
