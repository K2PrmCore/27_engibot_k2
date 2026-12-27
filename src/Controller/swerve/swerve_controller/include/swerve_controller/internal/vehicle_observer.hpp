#ifndef SWERVE_CONTROLLER__INTERNAL__VEHICLE_OBSERVER_HPP_
#define SWERVE_CONTROLLER__INTERNAL__VEHICLE_OBSERVER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "swerve_mpc_solver/swerve_mpc_solver.hpp"
#include "swerve_mpc_solver/swerve_types.hpp"
#include "swerve_vehicle_mhe/swerve_vehicle_mhe.hpp"

namespace engibot_controller::swerve_mpc
{

using swerve_mpc_solver::BodyVelocity;
using swerve_mpc_solver::Feedback;
using swerve_mpc_solver::JointValues;
using swerve_mpc_solver::ModuleValues;
using swerve_mpc_solver::joint_count;
using swerve_mpc_solver::module_count;
using swerve_mpc_solver::Solution;
using swerve_mpc_solver::Solver;
using swerve_mpc_solver::SolverDiagnostics;
using swerve_mpc_solver::TrackingGains;
using swerve_mpc_solver::default_power_limit_w;
using swerve_mpc_solver::prediction_dt;
using swerve_mpc_solver::tracking_effort;

// 可选整车 MHE 的 ROS 输入与计时封装：累积器和代次只由更新线程持有，
// MPC 线程按值接收会话号。
class VehicleObserver final
{
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    explicit VehicleObserver(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
    void start();
    void stop();
    bool uses_effort() const { return use_effort_; }
    void receive_acceleration(const sensor_msgs::msg::Imu & imu, std::int64_t ros_ns);

    void invalidate();
    std::uint64_t sample(
        TimePoint now, std::uint64_t generation, std::uint64_t command_session,
        const Feedback & feedback, const JointValues & effort, bool effort_valid, bool enabled);
    bool current(std::uint64_t mhe_session, std::int64_t stamp_ns, TimePoint now) const;

    std::int64_t stage(Solver & solver, std::uint64_t mhe_session, TimePoint sampled_at);
    void record(const Solver::EstimateUse & use, bool solved);

private:
    using Mhe = swerve_mhe::SwerveVehicleMhe;

    struct Observation
    {
        BodyVelocity values{};
        TimePoint stamp{};
    };

    struct Diagnostics
    {
        std::atomic<int> status{-1};
        std::atomic<int> identifiable{0};
        std::atomic<int> parameters{0};
        std::atomic<bool> valid{false};
        std::atomic<bool> applied{false};
        std::atomic<std::uint64_t> applied_count{0};
        std::atomic<std::int64_t> stamp_ns{0};
    };

    bool use_effort_{};
    bool use_acceleration_{};
    bool apply_{};
    double timeout_s_{};
    double observation_timeout_s_{};
    Clock::duration interval_{};
    std::shared_ptr<Diagnostics> diagnostics_;
    rclcpp::TimerBase::SharedPtr diagnostics_timer_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_subscription_;
    std::shared_ptr<realtime_tools::RealtimeBuffer<Observation>> velocity_;
    realtime_tools::RealtimeBuffer<Observation> acceleration_;
    std::unique_ptr<Mhe> mhe_;
    Mhe::InputAccumulator accumulator_{};
    Mhe::Sample sample_{};
    TimePoint mhe_session_start_{};
    TimePoint submitted_at_{};
    std::uint64_t mhe_session_{};
    std::uint64_t generation_{};
    std::uint64_t command_session_{};
    int sources_{-1};
};

}  // namespace engibot_controller::swerve_mpc

#endif  // SWERVE_CONTROLLER__INTERNAL__VEHICLE_OBSERVER_HPP_
