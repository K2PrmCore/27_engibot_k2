#ifndef ENGIBOT_CONTROL__JOINT_LQR_HPP_
#define ENGIBOT_CONTROL__JOINT_LQR_HPP_

#include <algorithm>
#include <cmath>

namespace engibot_control
{

// 离散水平关节模型：x = [q, omega]^T，x[k+1] = A x[k] + B tau[k]，
// A = [[1, h], [0, a]]，B = [c, d]^T；跟踪目标角 r 时误差状态 x_e = [q - r, omega]^T。
struct HorizontalJointModel
{
    double h;  // s
    double a;  // 1
    double c;  // rad/(N·m)
    double d;  // rad/(s·N·m)
};

// 由 J·qdd + b·qd = tau 精确零阶保持离散化：J > 0，b >= 0，dt > 0；负阻尼拒绝。
// 令 x = b·dt/J，f = (1 - exp(-x))/x，g = (1 - f)/x，极限 f = 1，g = 1/2；
// x 较小时用泰勒 g = 1/2 - x/6 + x²/24 - x³/120，f = 1 - x·g；否则用 expm1。
// 失败时清零 model。
inline bool make_horizontal_joint_model(
    double J, double b, double dt, HorizontalJointModel & model)
{
    model = HorizontalJointModel{0.0, 0.0, 0.0, 0.0};
    if (!std::isfinite(J) || J <= 0.0 || !std::isfinite(b) || b < 0.0 ||
        !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }

    const double x = b * dt / J;
    if (!std::isfinite(x)) {
        return false;
    }

    double f = 1.0;
    double g = 0.5;
    if (std::fabs(x) < 1e-3) {
        g = 0.5 - x / 6.0 + x * x / 24.0 - x * x * x / 120.0;
        f = 1.0 - x * g;
    } else {
        f = -std::expm1(-x) / x;
        g = (1.0 - f) / x;
    }
    const double a = std::exp(-x);
    const double h = dt * f;
    const double c = dt * dt / J * g;
    const double d = dt / J * f;
    if (!std::isfinite(a) || !std::isfinite(h) || !std::isfinite(c) ||
        !std::isfinite(d)) {
        return false;
    }

    model = HorizontalJointModel{h, a, c, d};
    return true;
}

// 误差状态 x_e = [q - r, omega]^T，r 为目标角，R 为力矩权重；
// 离散代价 sum (x_e^T Q x_e + R·tau^2)，Q = diag(q_angle, q_omega)。
struct JointLqrConfig
{
    double q_angle;  // Q(0,0)，角度误差权重
    double q_omega;  // Q(1,1)，角速度误差权重
    double R;        // R > 0，力矩权重
    int max_iterations{200};
    double tolerance{1e-10};
};

struct JointLqrGain
{
    double kq;       // N·m/rad
    double k_omega;  // N·m·s/rad
};

// 配置期求解 2x2 离散 Riccati 方程，返回可直接构造 JointStateFeedback 的增益。
// 固定点迭代最多 max_iterations 次，P 的最大元素变化 <= tolerance 视为收敛；
// 收敛后检查闭环 A - B K 稳定。失败时清零 gain；不在控制周期调用。
inline bool solve_joint_lqr(
    const HorizontalJointModel & model, const JointLqrConfig & config, JointLqrGain & gain)
{
    gain = JointLqrGain{0.0, 0.0};
    if (!std::isfinite(model.h) || !std::isfinite(model.a) ||
        !std::isfinite(model.c) || !std::isfinite(model.d)) {
        return false;
    }
    if (!std::isfinite(config.q_angle) || config.q_angle < 0.0 ||
        !std::isfinite(config.q_omega) || config.q_omega < 0.0 ||
        !std::isfinite(config.R) || config.R <= 0.0 ||
        config.max_iterations <= 0 || !std::isfinite(config.tolerance) ||
        config.tolerance < 0.0) {
        return false;
    }

    // 对称 P = [[p00, p01], [p01, p11]]，从 P0 = Q 开始迭代。
    double p00 = config.q_angle;
    double p01 = 0.0;
    double p11 = config.q_omega;
    double kq = 0.0;
    double k_omega = 0.0;
    bool converged = false;

    for (int i = 0; i < config.max_iterations; ++i) {
        const double pa00 = p00;
        const double pa01 = p00 * model.h + p01 * model.a;
        const double pa10 = p01;
        const double pa11 = p01 * model.h + p11 * model.a;

        const double g0 = model.c * pa00 + model.d * pa10;
        const double g1 = model.c * pa01 + model.d * pa11;
        const double s = config.R +
            model.c * (model.c * p00 + model.d * p01) +
            model.d * (model.c * p01 + model.d * p11);
        if (!std::isfinite(s) || s <= 0.0) {
            return false;
        }

        const double new_kq = g0 / s;
        const double new_k_omega = g1 / s;
        const double n00 = config.q_angle + pa00 - g0 * g0 / s;
        const double n01 = pa01 - g0 * g1 / s;
        const double n11 = config.q_omega + (model.h * pa01 + model.a * pa11) -
            g1 * g1 / s;
        if (!std::isfinite(new_kq) || !std::isfinite(new_k_omega) ||
            !std::isfinite(n00) || !std::isfinite(n01) || !std::isfinite(n11)) {
            return false;
        }

        const double change = std::max(
            std::fabs(n00 - p00),
            std::max(std::fabs(n01 - p01), std::fabs(n11 - p11)));
        p00 = n00;
        p01 = n01;
        p11 = n11;
        kq = new_kq;
        k_omega = new_k_omega;
        if (change <= config.tolerance) {
            converged = true;
            break;
        }
    }
    if (!converged) {
        return false;
    }

    // 二阶 Jury 条件：1 - trace + det > 0，1 + trace + det > 0，1 - det > 0。
    const double m00 = 1.0 - model.c * kq;
    const double m01 = model.h - model.c * k_omega;
    const double m10 = -model.d * kq;
    const double m11 = model.a - model.d * k_omega;
    const double trace = m00 + m11;
    const double det = m00 * m11 - m01 * m10;
    if (!std::isfinite(trace) || !std::isfinite(det) ||
        (1.0 - trace + det) <= 0.0 || (1.0 + trace + det) <= 0.0 ||
        (1.0 - det) <= 0.0) {
        return false;
    }

    gain = JointLqrGain{kq, k_omega};
    return true;
}

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__JOINT_LQR_HPP_
