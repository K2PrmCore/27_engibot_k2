#ifndef CONTROL_UTILS__JOINT_TYPES_HPP_
#define CONTROL_UTILS__JOINT_TYPES_HPP_

#include <cmath>

namespace control_utils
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

// dt 有限且为正，状态和参考均有限。
inline bool valid_joint_input(
    const JointState & state, const JointReference & reference, double dt)
{
    return std::isfinite(dt) && dt > 0.0 && std::isfinite(state.q) &&
        std::isfinite(state.omega) && std::isfinite(reference.q);
}

}  // namespace control_utils

#endif  // CONTROL_UTILS__JOINT_TYPES_HPP_
