#ifndef SWERVE_VEHICLE_MHE__PARAMETER_BOUNDS_HPP_
#define SWERVE_VEHICLE_MHE__PARAMETER_BOUNDS_HPP_

#include "swerve_vehicle_mhe/swerve_vehicle_mhe.hpp"
#include <algorithm>
#include <cmath>

namespace swerve_mhe {

struct ParameterBounds {
    double lower, upper;

    bool contains(double value) const {
        return value >= lower && value <= upper;
    }

    // 求解器在归一化坐标中约束参数。只修正容差内的越界，外部先验仍严格校验。
    double project(double value, double scale) const {
        const double bounded = std::clamp(value, lower, upper);
        return std::abs(value - bounded) <= SwerveVehicleEstimate::inequality_tolerance * scale
                   ? bounded : value;
    }
};

inline ParameterBounds parameter_bounds(const SwerveVehicleMhe::Config& cfg, int i) {
    if (i == 0)
        return {cfg.min_mass, cfg.max_mass};
    if (i == 1)
        return {cfg.min_yaw_inertia, cfg.max_yaw_inertia};
    if (i == 2)
        return {cfg.min_wheel_radius, cfg.max_wheel_radius};
    if ((i >= 3 && i < 7) || (i >= 15 && i < 19))
        return {1e-5, 1};  // 驱动、转向惯量
    if ((i >= 7 && i < 11) || (i >= 19 && i < 23))
        return {0, 2};  // 黏滞摩擦
    if (i < 27)
        return {0, 5};  // 库仑摩擦
    return {-5, 5};  // 力矩偏置
}

}  // namespace swerve_mhe

#endif  // SWERVE_VEHICLE_MHE__PARAMETER_BOUNDS_HPP_
