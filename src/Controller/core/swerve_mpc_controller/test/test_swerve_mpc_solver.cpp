#include "swerve_mpc_controller/swerve_mpc_solver.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace engibot_controller::swerve_mpc
{

TEST(SwerveMpcSolver, ZeroState)
{
    Solver solver;
    Solution solution;
    ASSERT_EQ(solver.solve({}, {}, 0.004, solution), 0);
    for (std::size_t j = 0; j < joint_count; ++j) {
        EXPECT_NEAR(solution.accel[j], 0.0, 1e-8);
        EXPECT_NEAR(solution.effort_ff[j], 0.0, 1e-8);
        EXPECT_DOUBLE_EQ(solution.torque_limit[j], j < module_count ? 10.0 : 5.0);
    }
}

TEST(SwerveMpcSolver, ForwardStepAndReset)
{
    Solver solver;
    Solution solution;
    Feedback feedback;
    const BodyVelocity forward{0.5, 0.0, 0.0};
    for (int step = 0; step < 3; ++step) {
        ASSERT_EQ(solver.solve(feedback, forward, 0.004, solution), 0);
        double drive_power = 0.0;
        for (std::size_t i = 0; i < module_count; ++i) {
            const double tau = solution.effort_ff[i];
            // A normalized input in [-1, 1] must have been converted to rad/s^2.
            EXPECT_GT(solution.accel[i], 1.0);
            EXPECT_NEAR(tau, 0.006 * solution.accel[i], 1e-9);
            drive_power += tau * solution.omega[i] + 0.06 * std::abs(solution.omega[i]) +
                0.8264462809917354 * tau * tau + 1.0;
            feedback.omega[i] += 0.004 * solution.accel[i];
        }
        EXPECT_LE(drive_power, 47.0 + 1e-6);
    }

    feedback.gyro_wz = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NE(solver.solve(feedback, forward, 0.004, solution), 0);
    EXPECT_EQ(solution.effort_ff, JointValues{});
    ASSERT_EQ(solver.solve({}, {}, 0.004, solution), 0);
    for (double tau : solution.effort_ff) {
        EXPECT_NEAR(tau, 0.0, 1e-8);
    }
}

TEST(SwerveMpcTracking, CurrentFeedbackAndFirstStepInterpolation)
{
    Solution solution;
    solution.torque_limit.fill(5.0);
    solution.accel[0] = 100.0;
    solution.effort_ff[0] = 0.6;
    solution.accel[4] = 10.0;
    solution.effort_ff[4] = 0.2;
    TrackingGains gains;
    gains.drive_kd.fill(0.4);
    gains.steer_kp.fill(2.0);
    gains.steer_kd.fill(0.1);

    Feedback feedback;
    feedback.omega[0] = 0.25;
    feedback.omega[4] = 0.02;
    feedback.steer_theta[0] = 2.0 * 3.14159265358979323846 + 0.1;
    JointValues effort{};
    ASSERT_TRUE(tracking_effort(solution, 0.005, feedback, gains, 292.0, effort));
    EXPECT_NEAR(effort[0], 0.6 + 0.4 * (0.5 - 0.25), 1e-10);
    EXPECT_NEAR(effort[4], 0.2 + 2.0 * (0.000125 - 0.1) + 0.1 * (0.05 - 0.02), 1e-10);
    EXPECT_FALSE(tracking_effort(solution, 0.011, feedback, gains, 292.0, effort));
}

TEST(SwerveMpcTracking, ClipBeforeWholePowerProjection)
{
    Solution solution;
    solution.effort_ff.fill(20.0);
    solution.torque_limit = {10, 10, 10, 10, 5, 5, 5, 5};
    Feedback feedback;
    feedback.omega.fill(2.0);
    JointValues effort{};
    ASSERT_TRUE(tracking_effort(solution, 0.0, feedback, {}, 292.0, effort));
    EXPECT_GT(effort[0], 0.0);
    EXPECT_LT(effort[0], 10.0);
    double watts = 0.0;
    for (std::size_t i = 0; i < module_count; ++i) {
        const double drive = effort[i];
        const double steer = effort[module_count + i];
        EXPECT_NEAR(drive, 2.0 * steer, 1e-10);
        watts += 2.0 * (drive + steer) + 2.0 * (0.060 + 0.015) + 2.0 +
            0.8264462809917354 * drive * drive + 2.448979591836735 * steer * steer;
    }
    EXPECT_NEAR(watts, 292.0, 1e-6);
    EXPECT_FALSE(tracking_effort(solution, 0.0, feedback, {}, 5.0, effort));
}

}  // namespace engibot_controller::swerve_mpc
