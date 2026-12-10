#include "arm_mit_controller_reference/modes/disable_mode.hpp"


namespace engibot_arm_controller{

void DisableMode::onEnter(const ArmState & state, const ArmTarget & target) {}

bool DisableMode::compute(
    const ArmState & state,
    const ArmTarget & target,
    const ArmGravityCompensation& compensation,
    double dt,
    ArmMitCommandFrame & output) {

        output = ArmMitCommandFrame{};
        return true;

}






}