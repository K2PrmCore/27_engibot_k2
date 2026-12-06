#ifndef ARM_MOTION_CONTROLLER_HPP__
#define ARM_MOTION_CONTROLLER_HPP__

#include "controller_interface/controller_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "arm_motion_controller/strategies/hold_strategy.hpp"
#include "arm_motion_controller/strategies/follow_strategy.hpp"
#include "arm_motion_controller/strategies/trajectory_strategy.hpp"
#include "arm_motion_controller/strategies/motion_types.hpp"

#include "engibot_arm_controller_interface/srv/set_motion_strategy.hpp"

#include <string>
#include <vector>
#include <atomic>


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
    std::vector<int> pos_cmd_indices_;
    std::vector<int> vel_cmd_indices_;

    // state_interfaces_ 中的索引。
    std::vector<int> pos_state_indices_;
    std::vector<int> vel_state_indices_;

    int find_command_interface(
        const std::string& joint,
        const std::string& interface);

    int find_state_interface(
        const std::string& joint,
        const std::string& interface);


    //
    HoldStrategy hold_strategy_;
    FollowStrategy follow_strategy_;

    MotionState state_{};
    MotionTarget target_{};
    MotionOutput output_frame_{};

    //
    MotionStrategy * current_active_strategy_self_{&hold_strategy_};
    MotionStrategyType current_active_strategy_type_{MotionStrategyType::Hold};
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
