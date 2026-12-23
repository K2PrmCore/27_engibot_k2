#pragma once

#include <algorithm>
#include <cmath>

namespace engibot_mujoco
{

struct MitCommand
{
    double position = 0.0;
    double velocity = 0.0;
    double effort = 0.0;
    double kp = 0.0;
    double kd = 0.0;
    double enable = 0.0;

    bool valid() const
    {
        return enable == 0.0 ||
            (enable == 1.0 && std::isfinite(position) && std::isfinite(velocity) &&
            std::isfinite(effort) && std::isfinite(kp) && std::isfinite(kd));
    }
};

struct MitLimits
{
    double lower;
    double upper;
    double v_limit;
    double t_limit;
    double max_kp;
    double max_kd;
    double effort_limit;
};

// Joint coordinates throughout. The controller already includes feedforward compensation.
inline double mit_effort(
    const MitCommand & command, const MitLimits & limits, double position, double velocity)
{
    if (command.enable != 1.0) {
        return 0.0;
    }
    const double target_position = std::clamp(command.position, limits.lower, limits.upper);
    const double target_velocity = std::clamp(command.velocity, -limits.v_limit, limits.v_limit);
    const double effort_ff = std::clamp(command.effort, -limits.t_limit, limits.t_limit);
    const double kp = std::clamp(command.kp, 0.0, limits.max_kp);
    const double kd = std::clamp(command.kd, 0.0, limits.max_kd);
    const double effort = effort_ff + kp * (target_position - position) +
        kd * (target_velocity - velocity);
    return std::clamp(effort, -limits.effort_limit, limits.effort_limit);
}

}  // namespace engibot_mujoco
