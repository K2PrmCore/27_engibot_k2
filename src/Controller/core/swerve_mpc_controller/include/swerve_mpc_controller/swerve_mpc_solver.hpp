#ifndef ENGIBOT_CONTROLLER__SWERVE_MPC_SOLVER_HPP_
#define ENGIBOT_CONTROLLER__SWERVE_MPC_SOLVER_HPP_

#include <array>
#include <cstddef>
#include <memory>

namespace engibot_controller::swerve_mpc
{

inline constexpr std::size_t module_count = 4;
inline constexpr std::size_t joint_count = 2 * module_count;
inline constexpr double prediction_dt = 0.010;
inline constexpr double default_power_limit_w = 292.0;  // 300 W minus the 8 W margin

// Drive, then steer. Both groups use FL, RL, RR, FR.
using ModuleValues = std::array<double, module_count>;
using JointValues = std::array<double, joint_count>;
using BodyVelocity = std::array<double, 3>;  // chassis vx, vy [m/s], wz [rad/s]

struct Feedback
{
    JointValues omega{};  // rad/s
    ModuleValues steer_theta{};  // rad
    double gyro_wz{};  // chassis yaw rate [rad/s]
};

struct Solution
{
    JointValues omega{};
    ModuleValues steer_theta{};
    JointValues accel{};  // applied acceleration [rad/s^2] over the first prediction step
    JointValues effort_ff{};  // N m
    JointValues torque_limit{};  // N m
};

struct TrackingGains
{
    ModuleValues drive_kd{};
    ModuleValues steer_kp{};
    ModuleValues steer_kd{};
};

class Solver final
{
public:
    explicit Solver(double power_limit_w = default_power_limit_w);
    ~Solver();

    void reset();
    int solve(const Feedback & feedback, BodyVelocity target_velocity, double control_dt,
              Solution & solution);

private:
    struct Workspace;
    std::unique_ptr<Workspace> workspace_;
};

bool tracking_effort(
    const Solution & solution, double age_s, const Feedback & feedback,
    const TrackingGains & gains, double power_limit_w, JointValues & effort);

}  // namespace engibot_controller::swerve_mpc

#endif  // ENGIBOT_CONTROLLER__SWERVE_MPC_SOLVER_HPP_
