#include "swerve_controller/internal/vehicle_observer.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

namespace engibot_controller::swerve_mpc
{

TEST(VehicleObserver, NominalFallbackKeepsFreshPlan)
{
    using namespace std::chrono_literals;
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_vehicle_observer");
    node->declare_parameter("mhe.use_effort", true);
    node->declare_parameter("mhe.use_imu_acceleration", false);
    node->declare_parameter("mhe.apply_corrections", true);
    node->declare_parameter("mhe.timeout_s", 0.2);
    node->declare_parameter("mhe.observation_timeout_s", 0.03);
    node->declare_parameter("mhe.rate_hz", 100.0);
    node->declare_parameter("mhe.body_velocity_topic", std::string{});

    VehicleObserver observer(node);
    observer.start();
    Solver solver;
    Solution solution;
    const Feedback feedback{};
    const BodyVelocity target{0.0, -0.9, 0.0};
    const auto now = VehicleObserver::Clock::now();
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count();
    const auto session = observer.sample(now, 1, 1, feedback, {}, true, true);

    // 先让 MPC 采用同会话的有效修正。观察器只有一个样本，尚无新解。
    swerve_mhe::SwerveVehicleEstimate estimate;
    estimate.generation = session;
    estimate.stamp_ns = stamp;
    estimate.valid = true;
    estimate.samples = 8;
    estimate.solver_status = 0;
    estimate.parameter_identifiable[2] = true;
    estimate.wheel_radius = 0.07;
    EXPECT_TRUE(solver.stage_estimate(estimate, session, stamp, stamp, 0.2));
    EXPECT_TRUE(solver.compute(feedback, target, 0.008, solution));
    EXPECT_TRUE(solver.estimate_use().applied);
    EXPECT_DOUBLE_EQ(solver.estimate_use().wheel_radius, estimate.wheel_radius);

    EXPECT_EQ(observer.stage(solver, session, now + 8ms), 0);
    EXPECT_TRUE(observer.current(session, stamp, now + 8ms));
    EXPECT_TRUE(solver.compute(feedback, target, 0.008, solution));
    EXPECT_FALSE(solver.estimate_use().applied);
    EXPECT_DOUBLE_EQ(solver.estimate_use().wheel_radius, swerve_mhe::model::wheel_radius);

    EXPECT_FALSE(observer.current(session, 0, now));
    EXPECT_FALSE(observer.current(session, stamp + 1, now));
    EXPECT_TRUE(observer.current(session, stamp, now + 200ms));
    EXPECT_FALSE(observer.current(session, stamp, now + 200ms + 1ns));
    observer.invalidate();
    EXPECT_FALSE(observer.current(session, stamp, now + 8ms));
    observer.stop();
    rclcpp::shutdown();
}

TEST(VehicleObserver, SelectCorrections)
{
    using Correction = Solver::Correction;
    swerve_mhe::SwerveVehicleEstimate e;
    e.generation = 1;
    e.stamp_ns = 1;
    e.valid = true;
    e.samples = 8;
    e.solver_status = 0;
    e.body_velocity[0] = 0.02;
    e.wheel_omega[0] = 0.1;
    e.steer_angle[0] = 0.01;
    e.steer_omega[0] = 0.02;
    e.parameter_identifiable[2] = true;
    e.wheel_radius = 0.07;
    const BodyVelocity target{0.0, -0.9, 0.0};
    for (auto mode : {Correction::Full, Correction::NoSteerOmega,
                      Correction::NoSteerAngle, Correction::ParametersOnly}) {
        SCOPED_TRACE(static_cast<int>(mode));
        Solver solver(default_power_limit_w, mode);
        Solution solution;
        ASSERT_TRUE(solver.stage_estimate(e, 1, 1, 1, 0.2));
        ASSERT_TRUE(solver.compute({}, target, 0.001, solution));
        const auto & use = solver.estimate_use();
        ASSERT_TRUE(use.applied);
        EXPECT_EQ(use.parameters, 1u);
        EXPECT_DOUBLE_EQ(use.wheel_radius, e.wheel_radius);
        const bool states = mode != Correction::ParametersOnly;
        EXPECT_DOUBLE_EQ(use.body_velocity[0], states ? 0.02 : 0.0);
        EXPECT_DOUBLE_EQ(solution.omega[0], states ? 0.1 : 0.0);
        EXPECT_DOUBLE_EQ(solution.steer_theta[0],
            states && mode != Correction::NoSteerAngle ? 0.01 : 0.0);
        EXPECT_DOUBLE_EQ(solution.omega[module_count],
            states && mode != Correction::NoSteerOmega ? 0.02 : 0.0);
        if (!states) {
            e.parameter_identifiable[2] = false;
            ASSERT_TRUE(solver.stage_estimate(e, 1, 1, 1, 0.2));
            ASSERT_TRUE(solver.compute({}, target, 0.001, solution));
            EXPECT_FALSE(solver.estimate_use().applied);
            EXPECT_DOUBLE_EQ(solver.estimate_use().wheel_radius, swerve_mhe::model::wheel_radius);
        }
    }
}

}  // namespace engibot_controller::swerve_mpc
