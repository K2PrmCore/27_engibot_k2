#ifndef ENGIBOT_ARM_MODE_BASICCLASS__HPP
#define ENGIBOT_ARM_MODE_BASICCLASS__HPP

#include <array>
#include <cstdint>

#include "engibot_arm_controller_interface/arm_reference.hpp"

namespace engibot_arm_controller {

enum class ArmControlMode : std::uint8_t {
    DisableMode,
    GravityMode,
    TrackingMode,
    LockingMode,
};

struct JointGains {
    std::array<double, ArmDof> kp{};
    std::array<double, ArmDof> kd{};
};

struct ArmState {
    std::array<double, ArmDof> position{};
    std::array<double, ArmDof> velocity{};
    std::array<double, ArmDof> effort{};
};

struct ArmTarget {
    std::array<double, ArmDof> position{};
    std::array<double, ArmDof> velocity{};
    bool valid{false};
};

struct ArmMitCommandFrame {
    std::array<double, ArmDof> position{};
    std::array<double, ArmDof> velocity{};
    std::array<double, ArmDof> effort_ff{};
    std::array<double, ArmDof> kp{};
    std::array<double, ArmDof> kd{};
};

struct ArmGravityCompensation {
    std::array<double, ArmDof> gravity_torque{};
    bool valid{false};
};

class ArmMode {
public:
    virtual ~ArmMode() = default;

    virtual void onEnter(const ArmState &, const ArmTarget &) {}
    virtual void onExit() {}

    virtual bool compute(
        const ArmState & state,
        const ArmTarget & target,
        const ArmGravityCompensation & compensation,
        double dt,
        ArmMitCommandFrame & output) = 0;
};

}  // namespace engibot_arm_controller

#endif  // ENGIBOT_ARM_MODE_BASICCLASS__HPP
