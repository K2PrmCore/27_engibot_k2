#ifndef SWERVE_MPC_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_
#define SWERVE_MPC_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/subscription.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "swerve_mpc_controller/swerve_mode_target.hpp"
#include "swerve_mpc_controller/swerve_motion_spec.hpp"
#include "swerve_mpc_controller/vehicle_observer.hpp"
#include "swerve_mpc_solver/swerve_mpc_solver.hpp"

namespace engibot_controller
{

class SwerveMpcController final :
    public MotionControllerBase<SwerveMotionSpec>
{
public:
    using Base = MotionControllerBase<SwerveMotionSpec>;
    ~SwerveMpcController() override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

private:
    using TimePoint = std::chrono::steady_clock::time_point;
    using Target = Base::Target;
    using Reference = Base::Reference;
    using CommandContext = Base::CommandContext;
    using Feedback = swerve_mpc::Feedback;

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
        std::uint64_t mhe_session{};
    };

    struct SolverResult
    {
        swerve_mpc::Solution solution{};
        TimePoint sampled_at{};
        std::uint64_t generation{};
        std::uint64_t mhe_session{};
        std::int64_t estimate_stamp_ns{};
        bool valid{false};
    };

    friend struct SwerveMpcControllerTestAccess;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void deactivate_controller() override;
    void cleanup_controller() override;
    bool bind_interfaces();
    void on_invalid_command() override;
    bool read_target(
        const CommandContext & context, Target & target) override;
    bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) override;
    bool read_feedback(Feedback & feedback) const;
    void on_reference_exit() override;

    bool fresh(TimePoint received_at, double timeout_s, TimePoint now) const;
    std::uint64_t sample_mhe(
        TimePoint now, std::uint64_t session, const Feedback & feedback);
    void submit_input(
        TimePoint now, const swerve_mpc::BodyVelocity & target_velocity,
        const Feedback & feedback, std::uint64_t mhe_session);
    void invalidate_input();
    void run_solver();
    void stop_solver();

    // 配置参数
    double max_wz_{};
    double imu_timeout_s_{};
    double feedback_timeout_s_{};
    double solution_timeout_s_{};
    double power_limit_w_{};
    swerve_mpc::TrackingGains gains_{};

    // 状态接口绑定
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> states_;

    // 接收器与通信
    realtime_tools::RealtimeBuffer<Imu> imu_buffer_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;

    // 算法
    std::shared_ptr<swerve_mpc::VehicleObserver> observer_;
    std::unique_ptr<swerve_mpc::Solver> solver_;

    // 运行时状态
    std::atomic<bool> running_{false};
    std::thread solver_thread_;
    std::mutex input_mutex_;
    SolverInput input_{};
    realtime_tools::RealtimeBuffer<SolverResult> result_buffer_;
    TimePoint activated_at_{};
    std::uint64_t generation_{};
    std::uint64_t last_swerve_epoch_{0};
    bool input_valid_{false};
};

}  // namespace engibot_controller

#endif  // SWERVE_MPC_CONTROLLER__SWERVE_MPC_CONTROLLER_HPP_
