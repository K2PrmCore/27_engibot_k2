#ifndef LOCKING_MODE__HPP
#define LOCKING_MODE__HPP

#include "arm_mode_basicclass.hpp"

namespace engibot_arm_controller{

class LockingMode final : public ArmMode {
public:
    void configure(const JointGains & gains);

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

    std::array<double, ArmDof> locking_position_{};

};


}

#endif