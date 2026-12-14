#ifndef ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_
#define ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_

#include <array>
#include <cstdint>

#include "engibot_arm_controller_interface/arm_reference.hpp"

namespace engibot_arm_controller {

enum class MotionStrategyType : std::uint8_t {
    Idle,
    Follow,
    Trajectory,
    Cartesian,
};

enum class MotionStatus : std::uint8_t {
    Idle,
    Running,
    Unknown,
};

struct MotionState {
    std::array<double, ArmDof> position{};
    std::array<double, ArmDof> velocity{};
};

struct MotionOutput {
    std::array<double, ArmDof> position{};
    std::array<double, ArmDof> velocity{};
    bool valid{false};
    MotionStatus status{MotionStatus::Idle};
};

struct MotionFollowTarget {
    std::array<double, ArmDof> position{};
    bool valid{false};
};

struct MotionCartesianTarget {
    std::array<double, 3> linear_velocity{};
    std::array<double, 3> angular_velocity{};
    bool valid{false};
};

struct MotionTarget {
    MotionFollowTarget follow{};
    MotionCartesianTarget cartesian{};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_
