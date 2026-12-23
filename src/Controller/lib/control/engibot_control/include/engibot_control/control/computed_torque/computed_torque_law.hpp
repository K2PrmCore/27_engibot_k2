#ifndef ENGIBOT_CONTROL__COMPUTED_TORQUE_LAW_HPP_
#define ENGIBOT_CONTROL__COMPUTED_TORQUE_LAW_HPP_

#include <cmath>

#include "engibot_control/control/control_law_base.hpp"
#include "engibot_control/dynamics/dynamics_base.hpp"

namespace engibot_control
{

template<typename JointVector>
struct ComputedTorqueState
{
    JointVector q{JointVector::Zero()};   // 单位：rad
    JointVector dq{JointVector::Zero()};  // 单位：rad/s
};

template<typename JointVector>
struct ComputedTorqueReference
{
    JointVector q_ref{JointVector::Zero()};    // 单位：rad
    JointVector dq_ref{JointVector::Zero()};   // 单位：rad/s
    JointVector ddq_ref{JointVector::Zero()};  // 单位：rad/s²
};

template<typename JointVector>
struct ComputedTorqueGains
{
    JointVector kp{JointVector::Zero()};  // 单位：1/s²
    JointVector kd{JointVector::Zero()};  // 单位：1/s
};

template<typename JointVector>
struct ComputedTorqueOutput
{
    JointVector tau{JointVector::Zero()};  // 单位：N·m
};

template<typename JointVector>
using ComputedTorqueControlLaw = ControlLawBase<
    ComputedTorqueState<JointVector>, ComputedTorqueReference<JointVector>,
    ComputedTorqueOutput<JointVector>>;

// tau = RNEA(q, dq, ddq_ref + kp * (q_ref - q) + kd * (dq_ref - dq))。
// 该控制律持有动力学接口与对角增益，无历史状态，也不负责使能。
template<typename JointVector>
class ComputedTorqueLaw final : public ComputedTorqueControlLaw<JointVector>
{
public:
    ComputedTorqueLaw(
        DynamicsBase<JointVector> & dynamics, const ComputedTorqueGains<JointVector> & gains)
    : dynamics_(dynamics), gains_(gains)
    {
    }

    bool compute(
        const ComputedTorqueState<JointVector> & state,
        const ComputedTorqueReference<JointVector> & reference,
        double dt, ComputedTorqueOutput<JointVector> & output) override
    {
        output.tau.setZero();
        if (!std::isfinite(dt) || dt <= 0.0 ||
            !state.q.allFinite() || !state.dq.allFinite() ||
            !reference.q_ref.allFinite() || !reference.dq_ref.allFinite() ||
            !reference.ddq_ref.allFinite() ||
            !gains_.kp.allFinite() || !gains_.kd.allFinite())
        {
            return false;
        }

        const JointVector ddq_cmd = reference.ddq_ref +
            gains_.kp.cwiseProduct(reference.q_ref - state.q) +
            gains_.kd.cwiseProduct(reference.dq_ref - state.dq);
        if (!ddq_cmd.allFinite()) {
            return false;
        }
        if (!dynamics_.compute_rnea(state.q, state.dq, ddq_cmd, output.tau)) {
            output.tau.setZero();
            return false;
        }
        return true;
    }

private:
    DynamicsBase<JointVector> & dynamics_;
    ComputedTorqueGains<JointVector> gains_;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__COMPUTED_TORQUE_LAW_HPP_
