#ifndef ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_
#define ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "arm_mit_controller/arm_reference.hpp"

namespace engibot_controller
{

enum class MotionStatus : std::uint8_t {
    Idle,
    Running,
    Unknown,
};

struct MotionState
{
    std::array<double, arm_reference::joint_count> position{};
    std::array<double, arm_reference::joint_count> velocity{};
};

struct MotionOutput
{
    std::array<double, arm_reference::joint_count> position{};
    std::array<double, arm_reference::joint_count> velocity{};
    bool valid{false};
    MotionStatus status{MotionStatus::Idle};
};

// 笛卡尔跟踪输入：仅末端线速度与角速度。
struct CartesianTarget
{
    std::array<double, 3> linear_velocity{};
    std::array<double, 3> angular_velocity{};
    bool valid{false};
};

// 绝对关节目标。旧点到点输入省略速度和时标时仍为静止终点。
struct JointTrajectoryTarget
{
    std::array<double, arm_reference::joint_count> position{};
    double duration_s{0.0};
    bool valid{false};
    std::array<double, arm_reference::joint_count> velocity{};
    std::int64_t stamp_ns{0};
};

// 定时轨迹共用的关节范围与速度限值。
struct JointLimits
{
    double max_joint_velocity{0.5};
    std::array<double, arm_reference::joint_count> lower_limit{};
    std::array<double, arm_reference::joint_count> upper_limit{};
    std::array<double, arm_reference::joint_count> max_velocity{};
};

inline bool validate_motion_limits(const JointLimits & config, JointLimits & effective)
{
    if (!std::isfinite(config.max_joint_velocity) || config.max_joint_velocity <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(config.lower_limit[i]) || !std::isfinite(config.upper_limit[i]) ||
            config.lower_limit[i] >= config.upper_limit[i] ||
            !std::isfinite(config.max_velocity[i]) || config.max_velocity[i] <= 0.0) {
            return false;
        }
    }
    effective = config;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        effective.max_velocity[i] =
            std::min(effective.max_velocity[i], effective.max_joint_velocity);
    }
    return true;
}

inline bool within_joint_limits(
    const JointLimits & limits,
    const std::array<double, arm_reference::joint_count> & position)
{
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(position[i]) ||
            position[i] < limits.lower_limit[i] ||
            position[i] > limits.upper_limit[i]) {
            return false;
        }
    }
    return true;
}

}  // namespace engibot_controller

#endif  // ARM_MOTION_CONTROLLER__MOTION_TYPES_HPP_
