#ifndef ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_
#define ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "arm_motion_controller/strategies/follow_strategy.hpp"
#include "engibot_arm_controller_interface/srv/set_motion_strategy.hpp"

namespace engibot_arm_controller {

using CallbackReturn = controller_interface::CallbackReturn;

class ArmMotionController : public controller_interface::ControllerInterface {
public:
    CallbackReturn on_init() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::return_type update(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    using SetMotionStrategy = engibot_arm_controller_interface::srv::SetMotionStrategy;
    using JointState = sensor_msgs::msg::JointState;
    using SteadyClock = std::chrono::steady_clock;
    using TimePoint = SteadyClock::time_point;

    struct JointInterfaces {
        std::size_t position_command;
        std::size_t velocity_command;

        std::size_t position_state;
        std::size_t velocity_state;
        std::size_t feedback_age_state;
        std::size_t error_label_state;
    };

    struct StrategyRequest {
        MotionStrategyType strategy{MotionStrategyType::Idle};
        TimePoint requested_at{};
    };

    struct FollowSample {
        MotionTarget target{};
        TimePoint target_at{};
    };

    bool configure_follow();
    bool bind_joint_interfaces();
    bool read_runtime_state();
    bool write_command_frame(const MotionOutput & frame);
    void stop_strategy();

    void follow_target_callback(const JointState & message);
    void set_motion_strategy_callback(
        const std::shared_ptr<SetMotionStrategy::Request> request,
        std::shared_ptr<SetMotionStrategy::Response> response);

    std::vector<std::string> joint_names_;
    std::string mit_controller_name_;
    std::array<JointInterfaces, ArmDof> joints_{};
    std::size_t reference_sequence_command_{};
    double reference_sequence_{};
    double feedback_timeout_s_{};
    double follow_target_timeout_s_{};

    realtime_tools::RealtimeBuffer<StrategyRequest> requested_strategy_;
    realtime_tools::RealtimeBuffer<FollowSample> follow_sample_;
    rclcpp::Service<SetMotionStrategy>::SharedPtr set_strategy_service_;
    rclcpp::Subscription<JointState>::SharedPtr follow_target_subscription_;

    FollowStrategy follow_strategy_;
    MotionStrategy * current_active_strategy_{nullptr};
    MotionState state_{};
    TimePoint active_request_at_{};
    TimePoint last_target_at_{};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_
