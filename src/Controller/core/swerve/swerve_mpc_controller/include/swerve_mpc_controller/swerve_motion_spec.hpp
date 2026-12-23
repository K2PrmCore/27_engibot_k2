#ifndef SWERVE_MPC_CONTROLLER__SWERVE_MOTION_SPEC_HPP_
#define SWERVE_MPC_CONTROLLER__SWERVE_MOTION_SPEC_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_control/control/mpc/swerve/swerve_types.hpp"
#include "engibot_controller_base/motion_controller_base.hpp"
#include "swerve_mit_controller/swerve_reference.hpp"

namespace engibot_controller
{

// 底盘 10 槽布局与释放协议：仅活动跟踪退出时写一次零帧并失效物理观测状态。
struct SwerveMotionSpec
{
    struct Target
    {
        engibot_control::swerve_mpc::BodyVelocity requested{};
    };

    struct Reference
    {
        engibot_control::swerve_mpc::JointValues effort{};
    };

    using Frame = std::array<double, swerve_reference::count>;

    static constexpr std::size_t reference_count = swerve_reference::count;
    static constexpr std::size_t sequence_slot = swerve_reference::reference_sequence;
    static constexpr std::size_t epoch_slot = swerve_reference::enable_epoch;
    static constexpr operator_command::Channel channel =
        operator_command::Channel::Swerve;
    static constexpr ReferenceReleasePolicy release_policy =
        ReferenceReleasePolicy::ZeroFrameOnExit;

    static std::vector<std::string> reference_names()
    {
        return swerve_reference::names(swerve_reference::joint_names);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        namespace ref = swerve_reference;
        for (std::size_t joint = 0; joint < ref::joint_count; ++joint) {
            frame[ref::effort(joint)] = reference.effort[joint];
        }
    }
};

}  // namespace engibot_controller

#endif  // SWERVE_MPC_CONTROLLER__SWERVE_MOTION_SPEC_HPP_
