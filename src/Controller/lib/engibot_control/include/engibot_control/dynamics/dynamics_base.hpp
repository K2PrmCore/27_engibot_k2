#ifndef ENGIBOT_CONTROL__DYNAMICS_BASE_HPP_
#define ENGIBOT_CONTROL__DYNAMICS_BASE_HPP_

namespace engibot_control
{

// 关节顺序固定；角度单位为 rad，力矩单位为 N·m。RNEA 与正动力学不包含独立的
// 摩擦模型。
template<typename JointVector>
class DynamicsBase
{
public:
    virtual ~DynamicsBase() = default;

    virtual bool compute_gravity(const JointVector & q, JointVector & gravity) = 0;
    virtual bool compute_rnea(
        const JointVector & q, const JointVector & dq,
        const JointVector & ddq, JointVector & tau) = 0;
    // compute_rnea 的逆运算：由关节力矩求解加速度 ddq。
    virtual bool compute_forward_dynamics(
        const JointVector & q, const JointVector & dq,
        const JointVector & tau, JointVector & ddq) = 0;
    // 独立关节摩擦模型：tau_f = fv * dq + fc * tanh(dq / velocity_deadband) + fo。
    virtual bool compute_friction(
        const JointVector & dq, JointVector & tau_f,
        double velocity_deadband = 1.0e-4) = 0;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__DYNAMICS_BASE_HPP_
