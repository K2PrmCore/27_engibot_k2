#ifndef ARM_MIT_CONTROLLER_REFERENCE_MODES_ARM_MODE_BASICCLASS_HPP_
#define ARM_MIT_CONTROLLER_REFERENCE_MODES_ARM_MODE_BASICCLASS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace engibot_arm_controller{

inline constexpr std::size_t ArmDof = 6;

enum class ArmControlMode : uint8_t {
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

  virtual void onEnter(
    const ArmState & state,
    const ArmTarget & target) {}

  virtual void onExit() {}

  virtual bool compute(
    const ArmState & state,
    const ArmTarget & target,
    const ArmGravityCompensation& compensation,
    double dt,
    ArmMitCommandFrame & output) = 0;
};

}   //namespace engibot_arm_controller

#endif  //ARM_MIT_CONTROLLER_REFERENCE_MODES_ARM_MODE_BASICCLASS_HPP_