#ifndef ENGIBOT_CONTROL__JOINT_PID_HPP_
#define ENGIBOT_CONTROL__JOINT_PID_HPP_

#include <algorithm>
#include <cmath>

#include "engibot_control/control/joint_control_law.hpp"

namespace engibot_control
{

// 误差 e = r - q，tau = kp·e + ki·I - kd·omega，I 限制在 ±integral_limit。
// 构造前应保证增益有限；integral_limit 非有限或为负时 compute 返回 false，不进入 clamp。
class JointPid final : public JointControlLaw
{
public:
    JointPid(double kp, double ki, double kd, double integral_limit)
    : kp_(kp), ki_(ki), kd_(kd), integral_limit_(integral_limit)
    {
    }

    void reset() override
    {
        integral_ = 0.0;
    }

    bool compute(
        const JointState & state, const JointReference & reference, double dt,
        JointOutput & output) override
    {
        output = JointOutput{0.0};
        if (!valid_joint_input(state, reference, dt)) {
            return false;
        }
        if (!std::isfinite(integral_limit_) || integral_limit_ < 0.0) {
            return false;
        }

        const double error = reference.q - state.q;
        if (!std::isfinite(error)) {
            return false;
        }
        const double candidate = integral_ + error * dt;
        if (!std::isfinite(candidate)) {
            return false;
        }

        // 本拍先更新并限制误差积分，再用更新后的积分计算力矩。
        const double integral = std::clamp(
            candidate, -integral_limit_, integral_limit_);
        const double tau = kp_ * error + ki_ * integral - kd_ * state.omega;
        if (!std::isfinite(tau)) {
            return false;
        }

        integral_ = integral;
        output.tau = tau;
        return true;
    }

private:
    const double kp_;
    const double ki_;
    const double kd_;
    const double integral_limit_;
    double integral_{0.0};
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__JOINT_PID_HPP_
