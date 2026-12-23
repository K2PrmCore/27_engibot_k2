#ifndef SWERVE_MPC_CONTROLLER__SWERVE_MODE_TARGET_HPP_
#define SWERVE_MPC_CONTROLLER__SWERVE_MODE_TARGET_HPP_

#include <algorithm>
#include <cmath>

#include "engibot_control/control/mpc/swerve/swerve_types.hpp"

namespace engibot_controller::swerve_mpc {

using engibot_control::swerve_mpc::BodyVelocity;
using engibot_control::swerve_mpc::Feedback;
using engibot_control::swerve_mpc::JointValues;
using engibot_control::swerve_mpc::ModuleValues;
using engibot_control::swerve_mpc::joint_count;
using engibot_control::swerve_mpc::kPi;
using engibot_control::swerve_mpc::module_count;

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

#endif  // SWERVE_MPC_CONTROLLER__SWERVE_MODE_TARGET_HPP_
