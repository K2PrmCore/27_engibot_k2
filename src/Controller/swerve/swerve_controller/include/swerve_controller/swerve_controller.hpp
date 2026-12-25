#ifndef SWERVE_CONTROLLER__SWERVE_CONTROLLER_HPP_
#define SWERVE_CONTROLLER__SWERVE_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/subscription.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "engibot_controller_base/mechanism_controller_base.hpp"
#include "swerve_controller/internal/vehicle_observer.hpp"
#include "swerve_mpc_solver/swerve_mpc_solver.hpp"
#include "swerve_mpc_solver/swerve_types.hpp"

namespace engibot_controller
{

class SwerveController final : public MechanismControllerBase<8>
{
public:
    SwerveController();
    ~SwerveController() override;

private:
    using Base = MechanismControllerBase<8>;
    using Feedback = Base::Feedback;
    using JointCommands = Base::JointCommands;
    using CommandSnapshot = Base::CommandSnapshot;
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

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

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_mechanism() override;
    void deactivate_mechanism() override;
    void cleanup_mechanism() override;
    void stop_mechanism() override;
    bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const override;
    bool prepare_mechanism(
        const CommandSnapshot & snapshot, std::uint8_t mode,
        const Feedback & feedback, double dt) override;
    bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) override;

    bool update_mpc(
        const CommandSnapshot & snapshot, const Feedback & feedback,
        double dt, JointCommands & commands, bool write_output);
    bool fresh(TimePoint received_at, double timeout_s, TimePoint now) const;
    std::uint64_t sample_mhe(
        TimePoint now, std::uint64_t command_session,
        const swerve_mpc::Feedback & feedback,
        const Feedback & base_feedback);
    void submit_input(
        TimePoint now, const swerve_mpc::BodyVelocity & target_velocity,
        const swerve_mpc::Feedback & feedback,
        std::uint64_t mhe_session);
    void invalidate_input();
    void run_solver();
    void stop_solver();

    double max_wz_{5.0};
    double imu_timeout_s_{};
    double solution_timeout_s_{};
    double tracking_timeout_s_{};
    double drive_rampdown_s_{};
    double power_limit_w_{};
    swerve_mpc::TrackingGains gains_{};

    realtime_tools::RealtimeBuffer<Imu> imu_buffer_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;

    std::shared_ptr<swerve_mpc::VehicleObserver> observer_;
    std::unique_ptr<swerve_mpc::Solver> solver_;

    std::atomic<bool> running_{false};
    std::thread solver_thread_;
    std::mutex input_mutex_;
    SolverInput input_{};
    realtime_tools::RealtimeBuffer<SolverResult> result_buffer_;
    TimePoint activated_at_{};
    std::uint64_t generation_{0};
    bool input_valid_{false};
    SolverResult active_result_{};
    swerve_mpc::JointValues last_effort_{};
};

}  // namespace engibot_controller

#endif  // SWERVE_CONTROLLER__SWERVE_CONTROLLER_HPP_
