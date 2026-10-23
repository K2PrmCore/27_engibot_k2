#ifndef DISABLE_MODE__HPP
#define DISABLE_MODE__HPP


#include "arm_mode_basicclass.hpp"

namespace engibot_arm_controller{

class DisableMode final : public ArmMode {
public:
    void onEnter(
        const ArmState & state,
        const ArmTarget & target) override;

    bool compute(
        const ArmState & state,
        const ArmTarget & target,
        const ArmGravityCompensation& compensation,
        double dt,
        ArmMitCommandFrame & output) override;

private:

};


}

#endif