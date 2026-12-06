#ifndef GRAVITY_MODE__HPP
#define GRAVITY_MODE__HPP

#include "arm_mode_basicclass.hpp"


namespace engibot_arm_controller{


class GravityMode final : public ArmMode {
public:
    void configure(const JointGains& gains);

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
    JointGains gains_{};
    
};

}


#endif
