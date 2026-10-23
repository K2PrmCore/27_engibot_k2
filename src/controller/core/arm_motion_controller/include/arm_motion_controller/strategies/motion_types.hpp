#ifndef MOTION_TYPES_HPP__
#define MOTION_TYPES_HPP__

#include <cstdint>
#include <array>

namespace engibot_arm_controller{

inline constexpr std::size_t MotionDof = 6;

enum class MotionStrategyType : uint8_t{
    Hold,
    Follow,
    Trajectory,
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

struct MotionTarget {
    std::array<double, MotionDof> position{};
    bool valid{false};
};

}



#endif  //MOTION_TYPES_HPP__
