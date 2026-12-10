#include "arm_mit_controller_reference/modes/tracking_mode.hpp"


namespace engibot_arm_controller{

void TrackingMode::onEnter(const ArmState & state, const ArmTarget & target) {}

void TrackingMode::configure(const JointGains & gains) {
    gains_ = gains;
}

bool TrackingMode::compute(
    const ArmState & state,
    const ArmTarget & target,
    const ArmGravityCompensation& compensation,
    double dt,
    ArmMitCommandFrame & output) {

    if (!target.valid) {
        return false;
    }

    output = ArmMitCommandFrame{};
    output.position = target.position;
    output.velocity = target.velocity;
    output.kp = gains_.kp;
    output.kd = gains_.kd;

    if (!compensation.valid) {
        return false;
    }

    output.effort_ff = compensation.gravity_torque;

    return true;
}






}