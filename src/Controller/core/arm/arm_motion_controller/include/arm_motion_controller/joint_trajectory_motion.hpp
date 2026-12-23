#ifndef ARM_MOTION_CONTROLLER__JOINT_TRAJECTORY_MOTION_HPP_
#define ARM_MOTION_CONTROLLER__JOINT_TRAJECTORY_MOTION_HPP_

#include <array>
#include <cstddef>

#include "arm_motion_controller/motion_types.hpp"
#include "engibot_control/trajectory/quintic/quintic_trajectory.hpp"

namespace engibot_controller
{

// 六轴共用段时钟，换段继承上一拍参考的解析状态。
class JointTrajectoryMotion
{
public:
    bool configure(const JointLimits & limits);

    void enter(const MotionState & state);
    void exit();
    bool update(
        const MotionState & state, const JointTrajectoryTarget & target,
        double dt, MotionOutput & output);

private:
    enum class State
    {
        Idle,
        Ready,
        Running,
    };

    void reset();

    JointLimits limits_{};
    std::array<engibot_control::QuinticTrajectory, arm_reference::joint_count> quintic_{};
    std::array<engibot_control::TrajectoryPoint, arm_reference::joint_count> reference_{};
    JointTrajectoryTarget goal_{};
    double elapsed_s_{0.0};
    State state_{State::Idle};
    bool configured_{false};
};

}  // namespace engibot_controller

#endif  // ARM_MOTION_CONTROLLER__JOINT_TRAJECTORY_MOTION_HPP_
