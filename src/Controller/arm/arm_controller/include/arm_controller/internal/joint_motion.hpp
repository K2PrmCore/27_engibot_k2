#ifndef ARM_CONTROLLER__INTERNAL__JOINT_MOTION_HPP_
#define ARM_CONTROLLER__INTERNAL__JOINT_MOTION_HPP_

#include <array>

#include "arm_controller/internal/arm_types.hpp"
#include "arm_controller/internal/quintic_trajectory.hpp"

namespace engibot_controller
{

// 六轴共用段时钟，换段继承上一拍参考的解析状态。
class JointMotion
{
public:
    bool configure(const JointLimits & limits);

    void enter(const ArmJointState & state);
    void exit();
    bool update(
        const ArmJointState & state, const JointTrajectoryTarget & target,
        double dt, ArmJointState & setpoint);

private:
    enum class State
    {
        Idle,
        Ready,
        Running,
    };

    void reset();

    JointLimits limits_{};
    std::array<control_utils::QuinticTrajectory, arm_joint_count> quintic_{};
    std::array<control_utils::TrajectoryPoint, arm_joint_count> reference_{};
    JointTrajectoryTarget goal_{};
    double elapsed_s_{0.0};
    State state_{State::Idle};
    bool configured_{false};
};

}  // namespace engibot_controller

#endif  // ARM_CONTROLLER__INTERNAL__JOINT_MOTION_HPP_
