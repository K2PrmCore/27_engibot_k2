// 由 vehicle_mhe_codegen.py 根据 k2 分配器模型生成。
#ifndef SWERVE_VEHICLE_MHE__MODEL_HPP_
#define SWERVE_VEHICLE_MHE__MODEL_HPP_
#include <array>

namespace swerve_mhe::model {
inline constexpr std::array<double, 4> mx{0.18, -0.18, -0.18, 0.18};
inline constexpr std::array<double, 4> my{0.185, 0.185, -0.185, -0.185};
inline constexpr std::array<double, 35> scale{40.0, 2.0, 0.065, 0.006, 0.006, 0.006, 0.006, 0.02, 0.02, 0.02, 0.02, 0.1, 0.1, 0.1, 0.1, 0.02, 0.02, 0.02, 0.02, 0.01, 0.01, 0.01, 0.01, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
inline constexpr double mass = 27.781566478551635;
inline constexpr double yaw_inertia = 1.4235428583830672;
inline constexpr double wheel_radius = 0.065;
inline constexpr double dt = 0.01;
inline constexpr double wheel_deadband = 0.2;
inline constexpr double steer_deadband = 0.1;
inline constexpr std::array<double, 4> drive_eff_inertia{0.006, 0.006, 0.006, 0.006};
inline constexpr std::array<double, 4> steer_eff_inertia{0.0009, 0.0009, 0.0009, 0.0009};
inline constexpr std::array<double, 4> drive_b{0.0, 0.0, 0.0, 0.0};
inline constexpr std::array<double, 4> steer_b{0.006, 0.006, 0.006, 0.006};
inline constexpr std::array<double, 4> drive_tau_c{0.0, 0.0, 0.0, 0.0};
inline constexpr std::array<double, 4> steer_tau_c{0.13, 0.13, 0.13, 0.13};
inline constexpr std::array<double, 4> drive_tau_0{0.0, 0.0, 0.0, 0.0};
inline constexpr std::array<double, 4> steer_tau_0{0.017, 0.017, 0.017, 0.017};
inline constexpr std::array<double, 4> drive_limit{243.605359, 243.605359, 243.605359, 243.605359};
inline constexpr std::array<double, 4> steer_limit{50.0, 50.0, 50.0, 50.0};
inline constexpr std::array<double, 3> body_limit{5.0, 5.0, 5.0};
}  // namespace swerve_mhe::model
#endif  // SWERVE_VEHICLE_MHE__MODEL_HPP_
