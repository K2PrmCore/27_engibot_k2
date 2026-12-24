#ifndef ARM_CONTROLLER__INTERNAL__ARM_TYPES_HPP_
#define ARM_CONTROLLER__INTERNAL__ARM_TYPES_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace engibot_controller
{

inline constexpr std::size_t arm_joint_count = 6;

// 六轴关节位置与速度统一载体（用于反馈状态与运动参考）。
struct ArmJointState
{
    std::array<double, arm_joint_count> position{};
    std::array<double, arm_joint_count> velocity{};
};

// 笛卡尔跟踪输入：末端线速度与角速度。
struct CartesianTwist
{
    std::array<double, 3> linear{};
    std::array<double, 3> angular{};
};

// 绝对关节目标，支持携带终点速度与采集时间戳。
struct JointTrajectoryTarget
{
    std::array<double, arm_joint_count> position{};
    std::array<double, arm_joint_count> velocity{};
    double duration_s{0.0};
    std::int64_t stamp_ns{0};
    bool valid{false};
};

// 定时轨迹共用的关节范围与速度限值。
struct JointLimits
{
    double max_joint_velocity{0.5};
    std::array<double, arm_joint_count> lower_limit{};
    std::array<double, arm_joint_count> upper_limit{};
    std::array<double, arm_joint_count> max_velocity{};
};

inline bool validate_motion_limits(const JointLimits & config, JointLimits & effective)
{
    if (!std::isfinite(config.max_joint_velocity) || config.max_joint_velocity <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        if (!std::isfinite(config.lower_limit[i]) || !std::isfinite(config.upper_limit[i]) ||
            config.lower_limit[i] >= config.upper_limit[i] ||
            !std::isfinite(config.max_velocity[i]) || config.max_velocity[i] <= 0.0) {
            return false;
        }
    }
    effective = config;
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        effective.max_velocity[i] =
            std::min(effective.max_velocity[i], effective.max_joint_velocity);
    }
    return true;
}

inline bool within_joint_limits(
    const JointLimits & limits,
    const std::array<double, arm_joint_count> & position)
{
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        if (!std::isfinite(position[i]) ||
            position[i] < limits.lower_limit[i] ||
            position[i] > limits.upper_limit[i]) {
            return false;
        }
    }
    return true;
}

}  // namespace engibot_controller

#endif  // ARM_CONTROLLER__INTERNAL__ARM_TYPES_HPP_
