#ifndef ARM_MOTION_CONTROLLER_REFERENCE_ARM_MOTION_CONTROLLER_HPP_
#define ARM_MOTION_CONTROLLER_REFERENCE_ARM_MOTION_CONTROLLER_HPP_

#include "controller_interface/controller_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "arm_motion_controller_reference/strategies/hold_strategy.hpp"
#include "arm_motion_controller_reference/strategies/follow_strategy.hpp"
#include "arm_motion_controller_reference/strategies/motion_types.hpp"

#include "engibot_arm_controller_interface/srv/set_motion_strategy.hpp"

#include <string>
#include <vector>
#include <array>
#include <atomic>
#include <chrono>


namespace engibot_arm_controller{

class ArmMotionController : public controller_interface::ControllerInterface
{
public:
    ArmMotionController() = default;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State & previous_state) override;



private:
    // 六轴名称，例如 engibot_arm_joint_1。
    std::vector<std::string> joint_names_;

    // 下游控制器实例名，不是插件类名。
    std::string mit_controller_name_{"arm_mit_controller"};

    // command_interfaces_ 中的索引。
    std::array<int, MotionDof> pos_cmd_indices_{};
    std::array<int, MotionDof> vel_cmd_indices_{};

    // state_interfaces_ 中的索引。
    std::array<int, MotionDof> pos_state_indices_{};
    std::array<int, MotionDof> vel_state_indices_{};

    int find_command_interface(const std::string & full_name);

    int find_state_interface(
        const std::string& joint,
        const std::string& interface);


    //
    HoldStrategy hold_strategy_;
    FollowStrategy follow_strategy_;

    MotionState state_{};
    MotionOutput output_frame_{};

    using SteadyClock = std::chrono::steady_clock;
    struct FollowSample {
        MotionFollowTarget target{};
        SteadyClock::time_point received_at{};
    };
    realtime_tools::RealtimeBuffer<FollowSample> follow_buffer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr follow_subscription_;
    SteadyClock::time_point activated_at_{};
    std::chrono::duration<double> follow_target_timeout_{0.2};

    void receive_follow_target(const sensor_msgs::msg::JointState & message);

    //
    MotionStrategy * active_strategy_{&hold_strategy_};
    MotionStrategyType active_strategy_type_{MotionStrategyType::Hold};
    std::atomic<MotionStrategyType> requested_strategy_{MotionStrategyType::Hold};

    //
    rclcpp::Service<engibot_arm_controller_interface::srv::SetMotionStrategy>::SharedPtr set_strategy_service_;

private:
    bool read_runtime_state();
    bool write_command_frame(const MotionOutput & frame);
    MotionStrategy * strategy_for(MotionStrategyType strategy);

    //
    void set_motion_strategy_callback(
        const std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Request> request,
        std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Response> response);

};


}


#endif
