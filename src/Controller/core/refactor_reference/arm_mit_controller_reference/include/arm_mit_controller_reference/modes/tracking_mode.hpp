#ifndef ARM_MIT_CONTROLLER_REFERENCE_MODES_TRACKING_MODE_HPP_
#define ARM_MIT_CONTROLLER_REFERENCE_MODES_TRACKING_MODE_HPP_

#include "arm_mode_basicclass.hpp"

namespace engibot_arm_controller{

class TrackingMode final : public ArmMode {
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

    std::array<double, ArmDof> hold_position_{};
};


}

#endif