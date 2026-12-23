#ifndef ENGIBOT_CONTROL__DLS_IK_HPP_
#define ENGIBOT_CONTROL__DLS_IK_HPP_

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace engibot_control
{

// 空间雅可比的阻尼最小二乘逆运动学：
// dq = J^T (J J^T + lambda^2 I)^-1 V_cmd。
// 阻尼平方项 lambda^2 的下限为 1e-6，对应等效阻尼系数 lambda 下限为 1e-3；
// 输入非法或非有限时清空 dq_out 并返回 false。
template<typename Jacobian, typename Twist, typename JointVector>
bool solve_dls_ik(
    const Jacobian & J, const Twist & V_cmd, double lambda, JointVector & dq_out)
{
    dq_out.setZero();
    if (!J.allFinite() || !V_cmd.allFinite() ||
        !std::isfinite(lambda) || lambda < 0.0) {
        return false;
    }
    const double lambda_sq = std::max(lambda * lambda, 1.0e-6);
    if (!std::isfinite(lambda_sq)) {
        return false;
    }
    using Square = Eigen::Matrix<
        double, Jacobian::RowsAtCompileTime, Jacobian::RowsAtCompileTime>;
    const Square A = J * J.transpose() + lambda_sq * Square::Identity();
    if (!A.allFinite()) {
        return false;
    }
    const Twist y = A.ldlt().solve(V_cmd);
    if (!y.allFinite()) {
        return false;
    }
    const JointVector result = J.transpose() * y;
    if (!result.allFinite()) {
        return false;
    }
    dq_out = result;
    return true;
}

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__DLS_IK_HPP_
