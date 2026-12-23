#include "arm_mit_controller/arm_control_law.hpp"

namespace engibot_arm_controller
{

void ArmControlLaw::configure(
    const JointGains & hold_gains,
    const JointGains & tracking_gains,
    const std::array<double, joint_count> & gravity_kd)
{
    hold_gains_ = hold_gains;
    tracking_gains_ = tracking_gains;
    gravity_kd_ = gravity_kd;
}

bool ArmControlLaw::compute(
    ArmControlState state,
    const ArmState & feedback,
    const ArmTarget & target,
    const ArmGravityCompensation & gravity,
    const std::array<double, joint_count> & hold_position,
    ArmCommand & command) const
{
    command = ArmCommand{};
    switch (state) {
        case ArmControlState::Disable:
            return true;
        case ArmControlState::Gravity:
            if (!gravity.valid) {
                return false;
            }
            command.position = feedback.position;
            command.velocity.fill(0.0);
            command.effort = gravity.gravity_torque;
            command.kp.fill(0.0);
            command.kd = gravity_kd_;
            return true;
        case ArmControlState::Hold:
            if (!gravity.valid) {
                return false;
            }
            command.position = hold_position;
            command.velocity.fill(0.0);
            command.effort = gravity.gravity_torque;
            command.kp = hold_gains_.kp;
            command.kd = hold_gains_.kd;
            return true;
        case ArmControlState::Tracking:
            if (!target.valid || !gravity.valid) {
                return false;
            }
            command.position = target.position;
            command.velocity = target.velocity;
            command.effort = gravity.gravity_torque;
            command.kp = tracking_gains_.kp;
            command.kd = tracking_gains_.kd;
            return true;
    }
    return false;
}

}  // namespace engibot_arm_controller
