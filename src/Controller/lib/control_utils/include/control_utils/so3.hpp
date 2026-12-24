#ifndef CONTROL_UTILS__SO3_HPP_
#define CONTROL_UTILS__SO3_HPP_

#include <algorithm>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace control_utils
{

inline Eigen::Matrix3d hat_so3(const Eigen::Vector3d & v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

// SO(3) 指数映射（罗德里格斯公式）：将旋转向量 omega 映射为旋转矩阵。
inline Eigen::Matrix3d exp_so3(const Eigen::Vector3d & omega)
{
    const double theta_sq = omega.squaredNorm();
    const double theta = std::sqrt(theta_sq);
    const Eigen::Matrix3d W = hat_so3(omega);
    if (theta < 1.0e-7) {
        return Eigen::Matrix3d::Identity() +
            (1.0 - theta_sq / 6.0) * W +
            (0.5 - theta_sq / 24.0) * (W * W);
    }
    const double a = std::sin(theta) / theta;
    const double b = (1.0 - std::cos(theta)) / theta_sq;
    return Eigen::Matrix3d::Identity() + a * W + b * (W * W);
}

// SO(3) 对数映射：将旋转矩阵 R 映射为旋转向量 omega。
inline Eigen::Vector3d log_so3(const Eigen::Matrix3d & R)
{
    const double cos_theta = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
    const double theta = std::acos(cos_theta);
    const Eigen::Vector3d v(
        0.5 * (R(2, 1) - R(1, 2)),
        0.5 * (R(0, 2) - R(2, 0)),
        0.5 * (R(1, 0) - R(0, 1)));
    if (theta < 1.0e-7) {
        return (1.0 + theta * theta / 6.0) * v;
    }
    if (theta > M_PI - 1.0e-3) {
        const Eigen::AngleAxisd aa(R);
        return aa.angle() * aa.axis();
    }
    return (theta / std::sin(theta)) * v;
}

}  // namespace control_utils

#endif  // CONTROL_UTILS__SO3_HPP_
