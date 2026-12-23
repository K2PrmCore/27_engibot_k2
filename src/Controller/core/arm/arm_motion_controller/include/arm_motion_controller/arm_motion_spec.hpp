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

namespace engibot_arm_controller
{

// 机械臂 15 槽布局与释放协议：无有效参考时清 NaN 且不消耗序号。
struct ArmMotionSpec
{
    struct Target
    {
        std::uint8_t execution_mode{
            engibot_controller::arm_reference::execution_release};
        CartesianTarget cartesian{};
        bool joint_follow{false};
    };

    struct Reference
    {
        MotionOutput frame{};
        std::uint8_t execution_mode{
            engibot_controller::arm_reference::execution_release};
    };

    using Frame = std::array<double, engibot_controller::arm_reference::count>;

    static constexpr std::size_t reference_count =
        engibot_controller::arm_reference::count;
    static constexpr std::size_t sequence_slot =
        engibot_controller::arm_reference::reference_sequence;
    static constexpr std::size_t epoch_slot =
        engibot_controller::arm_reference::enable_epoch;
    static constexpr engibot_controller::operator_command::Channel channel =
        engibot_controller::operator_command::Channel::Arm;
    static constexpr engibot_controller::ReferenceReleasePolicy release_policy =
        engibot_controller::ReferenceReleasePolicy::ClearSlots;

    static std::vector<std::string> reference_names(
        const std::vector<std::string> & joints)
    {
        return engibot_controller::arm_reference::names(joints);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        namespace ref = engibot_controller::arm_reference;
        for (std::size_t joint = 0; joint < joint_count; ++joint) {
            frame[ref::position(joint)] = reference.frame.position[joint];
            frame[ref::velocity(joint)] = reference.frame.velocity[joint];
        }
        frame[ref::execution_mode] = static_cast<double>(reference.execution_mode);
    }
};

}  // namespace engibot_arm_controller

#endif  // ARM_MOTION_CONTROLLER__ARM_MOTION_SPEC_HPP_
