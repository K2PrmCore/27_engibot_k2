#ifndef ENGIBOT_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_
#define ENGIBOT_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <rclcpp/subscription.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "swerve_mpc_controller/swerve_mpc_solver.hpp"

namespace engibot_controller
{

class SwerveMpcController final : public controller_interface::ControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;
    using ReturnType = controller_interface::return_type;

    ~SwerveMpcController() override;
    CallbackReturn on_init() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    ReturnType update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    using TimePoint = std::chrono::steady_clock::time_point;

    struct Command
    {
        swerve_mpc::BodyVelocity target_velocity{};
        TimePoint received_at{};
    };

    struct Imu
    {
        double gyro_wz{};
        TimePoint received_at{};
    };

    struct SolverInput
    {
        swerve_mpc::Feedback feedback{};
        swerve_mpc::BodyVelocity target_velocity{};
        TimePoint sampled_at{};
        std::uint64_t generation{};
    };

    struct SolverResult
    {
        swerve_mpc::Solution solution{};
        TimePoint sampled_at{};
        std::uint64_t generation{};
        bool valid{false};
    };

    bool read_feedback(swerve_mpc::Feedback & feedback) const;
    void run_solver();
    void stop_solver();
    void write_frame(const swerve_mpc::JointValues & effort);
    void release_frame();

    std::string mit_controller_name_;
    double cmd_timeout_s_{};
    double imu_timeout_s_{};
    double feedback_timeout_s_{};
    double solution_timeout_s_{};
    double power_limit_w_{};
    swerve_mpc::TrackingGains gains_{};

    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> commands_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> states_;
    realtime_tools::RealtimeBuffer<Command> command_buffer_;
    realtime_tools::RealtimeBuffer<Imu> imu_buffer_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;

    std::unique_ptr<swerve_mpc::Solver> solver_;
    std::atomic<bool> running_{false};
    std::thread solver_thread_;
    std::mutex input_mutex_;
    SolverInput input_{};
    realtime_tools::RealtimeBuffer<SolverResult> result_buffer_;

    TimePoint activated_at_{};
    std::uint64_t generation_{};
    std::uint64_t reference_sequence_{};
    bool input_valid_{false};
    bool tracking_{false};
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_
