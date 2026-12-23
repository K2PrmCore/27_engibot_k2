#ifndef SWERVE_MPC_SOLVER__SWERVE_TYPES_HPP_
#define SWERVE_MPC_SOLVER__SWERVE_TYPES_HPP_

#include <array>
#include <cstddef>

namespace engibot_control::swerve_mpc
{

inline constexpr std::size_t module_count = 4;
inline constexpr std::size_t joint_count = 2 * module_count;
inline constexpr double kPi = 3.14159265358979323846;

// 前四个为驱动轮、后四个为转向轴，两组均按左前、左后、右后、右前排列。
using ModuleValues = std::array<double, module_count>;
using JointValues = std::array<double, joint_count>;
using BodyVelocity = std::array<double, 3>;  // 单位：vx、vy 为 m/s，wz 为 rad/s

struct Feedback
{
    JointValues omega{};          // 驱动轮与转向轴角速度，单位：rad/s
    ModuleValues steer_theta{};   // 转向角，单位：rad
    double gyro_wz{};             // 车体偏航角速度，单位：rad/s
};

}  // namespace engibot_control::swerve_mpc

#endif  // SWERVE_MPC_SOLVER__SWERVE_TYPES_HPP_
