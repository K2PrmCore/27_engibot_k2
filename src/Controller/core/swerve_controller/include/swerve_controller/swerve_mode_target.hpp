#ifndef SWERVE_CONTROLLER__SWERVE_MODE_TARGET_HPP_
#define SWERVE_CONTROLLER__SWERVE_MODE_TARGET_HPP_

#include <algorithm>
#include <cmath>

#include "swerve_mpc_solver/swerve_types.hpp"

namespace engibot_controller::swerve_mpc {

using swerve_mpc_solver::BodyVelocity;
using swerve_mpc_solver::Feedback;
using swerve_mpc_solver::JointValues;
using swerve_mpc_solver::ModuleValues;
using swerve_mpc_solver::joint_count;
using swerve_mpc_solver::kPi;
using swerve_mpc_solver::module_count;

// Manager 已给出车体系速度。保留普通转向，只限制偏航角速度。
inline bool compute_target(const BodyVelocity & requested, double max_wz, BodyVelocity & target)
{
    if (!std::all_of(requested.begin(), requested.end(),
            [](double value) { return std::isfinite(value); })) {
        return false;
    }
    target = requested;
    target[2] = std::clamp(requested[2], -max_wz, max_wz);
    return true;
}

}  // namespace engibot_controller::swerve_mpc

#endif  // SWERVE_CONTROLLER__SWERVE_MODE_TARGET_HPP_
