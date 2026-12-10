#include "arm_mit_controller_reference/modes/gravity_mode.hpp"


namespace engibot_arm_controller{

void GravityMode::onEnter(const ArmState & state, const ArmTarget & target) {

}

void GravityMode::configure(const JointGains & gains)
{
    gains_ = gains;
}


bool GravityMode::compute(
    const ArmState & state,
    const ArmTarget & target,
    const ArmGravityCompensation& compensation,
    double dt,
    ArmMitCommandFrame & output) {


    output = ArmMitCommandFrame{};
    if (!compensation.valid) {
        return false;
    }

    output.position = state.position;
    output.velocity.fill(0.0);
    output.effort_ff = compensation.gravity_torque;
    output.kp.fill(0.0);
    output.kd = gains_.kd;
    
    return true;
}




}