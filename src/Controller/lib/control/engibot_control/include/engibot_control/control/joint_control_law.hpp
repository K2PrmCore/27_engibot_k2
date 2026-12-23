#ifndef ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_
#define ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_

#include <cmath>

#include "engibot_control/control/control_law_base.hpp"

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

// 同一关节控制律引用同时提供 reset 与 ControlLawBase 的 compute。
class JointControlLaw : public ControlLawBase<JointState, JointReference, JointOutput>
{
public:
    virtual void reset() = 0;
};

// dt 有限且为正，状态和参考均有限。
inline bool valid_joint_input(const JointState & state, const JointReference & reference, double dt)
{
    return std::isfinite(dt) && dt > 0.0 && std::isfinite(state.q) &&
        std::isfinite(state.omega) && std::isfinite(reference.q);
}

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__JOINT_CONTROL_LAW_HPP_
