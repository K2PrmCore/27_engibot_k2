#include "arm_mit_controller/arm_control_law.hpp"

namespace engibot_controller
{

void ArmControlLaw::configure(
    const mit::JointGains<arm_reference::joint_count> & hold_gains,
    const mit::JointGains<arm_reference::joint_count> & tracking_gains,
    const std::array<double, arm_reference::joint_count> & gravity_kd)
{
    hold_gains_ = hold_gains;
    tracking_gains_ = tracking_gains;
    gravity_kd_ = gravity_kd;
}

bool ArmControlLaw::compute(
    const ArmState & state,
    const ArmControlInput & reference,
    double dt,
    ArmCommand & command)
{
    (void)dt;
    command = ArmCommand{};
    switch (reference.state) {
        case ArmControlState::Disable:
            return true;
        case ArmControlState::Gravity:
            if (!reference.gravity.valid) {
                return false;
            }
            command.position = state.position;
            command.velocity.fill(0.0);
            command.effort = reference.gravity.gravity_torque;
            command.kp.fill(0.0);
            command.kd = gravity_kd_;
            return true;
        case ArmControlState::Hold:
            if (!reference.gravity.valid) {
                return false;
            }
            command.position = reference.hold_position;
            command.velocity.fill(0.0);
            command.effort = reference.gravity.gravity_torque;
            command.kp = hold_gains_.kp;
            command.kd = hold_gains_.kd;
            return true;
        case ArmControlState::Tracking:
            if (!reference.target.valid || !reference.gravity.valid) {
                return false;
            }
            command.position = reference.target.position;
            command.velocity = reference.target.velocity;
            command.effort = reference.gravity.gravity_torque;
            command.kp = tracking_gains_.kp;
            command.kd = tracking_gains_.kd;
            return true;
    }
    return false;
}

}  // namespace engibot_controller
