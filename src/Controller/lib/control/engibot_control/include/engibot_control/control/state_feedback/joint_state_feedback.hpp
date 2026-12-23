#ifndef ENGIBOT_CONTROL__JOINT_STATE_FEEDBACK_HPP_
#define ENGIBOT_CONTROL__JOINT_STATE_FEEDBACK_HPP_

#include <cmath>

#include "engibot_control/control/joint_control_law.hpp"

namespace engibot_control
{

// 给定增益：tau = kq·(r - q) - k_omega·omega。
// 增益由调用者给定，可来自本包 joint_lqr.hpp 的配置期求解或外部 LQR 设计；
// 手填增益若未经 LQR 设计，只称给定增益状态反馈。
class JointStateFeedback final : public JointControlLaw
{
public:
    JointStateFeedback(double kq, double k_omega)
    : kq_(kq), k_omega_(k_omega)
    {
    }

    void reset() override {}  // 给定增益，无历史状态。

    bool compute(
        const JointState & state, const JointReference & reference, double dt,
        JointOutput & output) override
    {
        output = JointOutput{0.0};
        if (!valid_joint_input(state, reference, dt)) {
            return false;
        }

        const double error = reference.q - state.q;
        const double tau = kq_ * error - k_omega_ * state.omega;
        if (!std::isfinite(error) || !std::isfinite(tau)) {
            return false;
        }

        output.tau = tau;
        return true;
    }

private:
    const double kq_;
    const double k_omega_;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__JOINT_STATE_FEEDBACK_HPP_
