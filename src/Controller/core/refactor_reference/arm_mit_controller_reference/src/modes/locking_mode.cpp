#include "arm_mit_controller_reference/modes/locking_mode.hpp"


namespace engibot_arm_controller{

void LockingMode::onEnter(const ArmState & state, const ArmTarget & target) {
    locking_position_ = state.position;
}

void LockingMode::configure(const JointGains & gains) {
    gains_ = gains;
}

bool LockingMode::compute(
    const ArmState & state,
    const ArmTarget & target,
    const ArmGravityCompensation& compensation,
    double dt,
    ArmMitCommandFrame & output) {

    output = ArmMitCommandFrame{};
    output.position = locking_position_;
    output.kp = gains_.kp;
    output.kd = gains_.kd;

    if (!compensation.valid) {
        return false;
    }

    output.effort_ff = compensation.gravity_torque;

    return true;
}






}