#ifndef SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_ESTIMATE_HPP_
#define SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_ESTIMATE_HPP_

#include <array>
#include <cstdint>
#include <cstddef>

namespace swerve_mhe {

struct SwerveVehicleEstimate {
    static constexpr double inequality_tolerance = 1e-5;

    std::uint64_t sequence{0};
    std::int64_t stamp_ns{0};
    std::array<double, 3> body_velocity{};
    std::array<double, 4> wheel_omega{};
    std::array<double, 4> steer_angle{};
    std::array<double, 4> steer_omega{};
    double mass{0.0};
    double yaw_inertia{0.0};
    double wheel_radius{0.0};
    std::array<double, 4> drive_inertia{};
    std::array<double, 4> drive_viscous{};
    std::array<double, 4> drive_coulomb{};
    std::array<double, 4> steer_inertia{};
    std::array<double, 4> steer_viscous{};
    std::array<double, 4> steer_coulomb{};
    std::array<double, 4> drive_offset{}, steer_offset{};
    // 计入纵向车体载荷后的局部等效惯量，仅用于诊断；分配器仍使用标定的轴惯量。
    std::array<double, 4> drive_effective_inertia{};
    std::array<bool, 35> parameter_identifiable{};
    std::uint64_t generation{0};
    // 求解时刻对应的测量值；MPC 将估计的新息推进到当前传感器采样时刻，
    // 避免回放过期状态。
    std::array<double, 3> measured_body_velocity{};
    std::array<double, 4> measured_wheel_omega{}, measured_steer_angle{}, measured_steer_omega{};
    double residual_stationarity{0.0}, residual_dynamics{0.0};
    double residual_inequality{0.0}, residual_complementarity{0.0};
    int iterations{0};
    double solve_time_us{0.0};
    double measurement_rms{0.0};
    std::size_t samples{0};
    int solver_status{-1};
    bool valid{false};

    bool quality_ok() const noexcept {
        const auto within = [](double residual, double limit) {
            return residual >= 0.0 && residual <= limit;
        };
        return solver_status == 0 && samples >= 2 &&
            measurement_rms >= 0.0 && measurement_rms < 2.0 &&
            within(residual_stationarity, 1e-3) && within(residual_dynamics, 1e-5) &&
            within(residual_inequality, inequality_tolerance) &&
            within(residual_complementarity, 1e-5);
    }
};

}  // namespace swerve_mhe

#endif  // SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_ESTIMATE_HPP_
