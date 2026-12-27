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

}  // namespace engibot_controller::swerve_mpc
