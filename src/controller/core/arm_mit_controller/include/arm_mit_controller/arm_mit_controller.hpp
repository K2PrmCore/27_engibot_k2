#ifndef ENGIBOT_CONTROLLER__ARM_CONTROLLER_HPP_
#define ENGIBOT_CONTROLLER__ARM_CONTROLLER_HPP_

#include <controller_interface/chainable_controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <string>
#include <vector>
#include <cmath>
#include <atomic>
#include <memory>
#include <realtime_tools/realtime_buffer.hpp>

#include "arm_mit_controller/modes/disable_mode.hpp"
#include "arm_mit_controller/modes/gravity_mode.hpp"
#include "arm_mit_controller/modes/locking_mode.hpp"
#include "arm_mit_controller/modes/tracking_mode.hpp"
#include "arm_mit_controller/modes/arm_mode_basicclass.hpp"

#include "engibot_arm_controller_interface/srv/set_arm_mode.hpp"

#include "arm_dynamics/kdl_gravity_solver.hpp"

namespace engibot_arm_controller {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

struct ArmGravityConfig {
    std::string base_link = "engibot_arm_dummy_link";
    std::string tip_link = "engibot_arm_link_6";
    std::array<double, ArmDof> gravity_gains{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
};

struct ArmGravityOutput {
    std::array<double, ArmDof> gravity_raw_tau{};
    std::array<double, ArmDof> gravity_scaled_tau{};
};


class ArmMitController
  : public controller_interface::ChainableControllerInterface {
public:
    ArmMitController();
    CallbackReturn on_init() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;


protected:
    std::vector<hardware_interface::CommandInterface>
    on_export_reference_interfaces() override;

    controller_interface::return_type
    update_reference_from_subscribers() override;

    controller_interface::return_type
    update_and_write_commands(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;


private:
    int find_command_interface(const std::string & joint, const std::string & interface);
    int find_state_interface(const std::string & joint, const std::string & interface);

    ArmMode * strategy_for(ArmControlMode mode);
    bool read_runtime_state();
    bool write_command_frame(const ArmMitCommandFrame & frame);

    DisableMode disable_mode_;
    GravityMode gravity_mode_;
    LockingMode locking_mode_;
    TrackingMode tracking_mode_;

    ArmMode * current_active_strategy_{&disable_mode_};
    ArmControlMode current_active_mode_{ArmControlMode::DisableMode};

    ArmState state_{};
    ArmTarget target_{};
    ArmMitCommandFrame mit_frame_{};
    ArmGravityCompensation gravity_compensation_{};

    std::vector<std::string> joint_names_;

    //存interface indices
    std::vector<int> pos_cmd_indices_;
    std::vector<int> vel_cmd_indices_;
    std::vector<int> eff_cmd_indices_;
    std::vector<int> kp_cmd_indices_;
    std::vector<int> kd_cmd_indices_;
    std::vector<int> pos_state_indices_;
    std::vector<int> vel_state_indices_;
    std::vector<int> eff_state_indices_;

    //gravity
    realtime_tools::RealtimeBuffer<std::shared_ptr<KdlSolver>> kdl_solver_buffer_;
    ArmGravityOutput gravity_output_;
    ArmGravityConfig gravity_config_;

private:
    void set_arm_mode_callback(
        const std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Request> request,
        std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Response> response);

    void robot_description_callback(
        const std_msgs::msg::String::SharedPtr message);

    rclcpp::Service<engibot_arm_controller_interface::srv::SetArmMode>::SharedPtr set_mode_service_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;

    std::atomic<ArmControlMode> requested_mode_{ArmControlMode::DisableMode};

    //gravity
    bool update_robot_description(const std::string & urdf_string);
    bool kdl_is_ready();
    bool compute_gravity_compensation();

};


}   //namesoace engibot_arm_controller


#endif