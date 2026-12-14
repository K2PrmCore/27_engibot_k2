#ifndef TRACKING_MODE__HPP
#define TRACKING_MODE__HPP

#include "arm_mode_basicclass.hpp"

namespace engibot_arm_controller {

class TrackingMode final : public ArmMode {
public:
    void configure(const JointGains & gains);

    void onEnter(
        const ArmState & state,
        const ArmTarget & target) override;

    bool compute(
        const ArmState & state,
        const ArmTarget & target,
        const ArmGravityCompensation & compensation,
        double dt,
        ArmMitCommandFrame & output) override;

private:
    JointGains gains_{};
};

}  // namespace engibot_arm_controller

#endif  // TRACKING_MODE__HPP
