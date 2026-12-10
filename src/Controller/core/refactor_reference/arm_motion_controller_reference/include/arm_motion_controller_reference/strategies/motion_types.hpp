#ifndef ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_MOTION_TYPES_HPP_
#define ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_MOTION_TYPES_HPP_

#include <cstdint>
#include <array>

namespace engibot_arm_controller{

inline constexpr std::size_t MotionDof = 6;

enum class MotionStrategyType : uint8_t{
  Hold,
  Follow,
  Trajectory,
  Cartesian,
};

enum class MotionStatus : uint8_t{
  Idle,
  Running,
  Unknown,
};

struct MotionState {
  std::array<double, MotionDof> position{};
  std::array<double, MotionDof> velocity{};
};

struct MotionOutput {
  std::array<double, MotionDof> position{};
  std::array<double, MotionDof> velocity{};
  bool valid{false};
  MotionStatus status{MotionStatus::Idle};
};

struct MotionFollowTarget {
  std::array<double, MotionDof> position{};
  bool valid{false};
};

struct MotionCartesianTarget {
  //[vx, vy, vz]
  std::array<double, 3> linear_velocity{};
  //[wx, wy, wz]
  std::array<double, 3> angular_velocity{};
  bool valid{false};
};

struct MotionTarget {
  MotionFollowTarget followtarget{};
  MotionCartesianTarget cartesiantarget{};
};

}



#endif  //ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_MOTION_TYPES_HPP_
