#ifndef ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_
#define ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_

#include <cmath>

namespace engibot_control
{

struct JointState
{
    double q;      // 单位：rad
    double omega;  // 单位：rad/s
};

struct JointReference
{
    double q;  // 单位：rad
};

struct JointOutput
{
    double tau;  // 单位：N·m
};

// 单轴关节控制律统一接口：输入状态与参考角，输出力矩。
class JointControlLaw
{
public:
    virtual ~JointControlLaw() = default;

    virtual void reset() = 0;
    virtual bool compute(
        const JointState & state, const JointReference & reference,
        double dt, JointOutput & output) = 0;
};

// dt 有限且为正，状态和参考均有限。
inline bool valid_joint_input(const JointState & state, const JointReference & reference, double dt)
{
    return std::isfinite(dt) && dt > 0.0 && std::isfinite(state.q) &&
        std::isfinite(state.omega) && std::isfinite(reference.q);
}

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_
