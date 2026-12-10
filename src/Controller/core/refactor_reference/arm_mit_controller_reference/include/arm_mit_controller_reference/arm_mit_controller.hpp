#ifndef ARM_MIT_CONTROLLER_REFERENCE_ARM_MIT_CONTROLLER_HPP_
#define ARM_MIT_CONTROLLER_REFERENCE_ARM_MIT_CONTROLLER_HPP_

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

#include "arm_mit_controller_reference/modes/disable_mode.hpp"
#include "arm_mit_controller_reference/modes/gravity_mode.hpp"
#include "arm_mit_controller_reference/modes/locking_mode.hpp"
#include "arm_mit_controller_reference/modes/tracking_mode.hpp"
#include "arm_mit_controller_reference/modes/arm_mode_basicclass.hpp"

#include "engibot_arm_controller_interface/srv/set_arm_mode.hpp"

#include "arm_dynamics_reference/cartesian_solver.hpp"

namespace engibot_arm_controller {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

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

    ArmMode * mode_for(ArmControlMode mode);
    bool read_runtime_state();
    bool write_command_frame(const ArmMitCommandFrame & frame);

    DisableMode disable_mode_;
    GravityMode gravity_mode_;
    LockingMode locking_mode_;
    TrackingMode tracking_mode_;

    ArmMode * active_mode_implementation_{&disable_mode_};
    ArmControlMode active_mode_{ArmControlMode::DisableMode};

    ArmState state_{};
    ArmTarget target_{};
    ArmMitCommandFrame mit_frame_{};
    ArmGravityCompensation gravity_compensation_{};

    std::vector<std::string> joint_names_;

    //存interface indices
    std::array<int, ArmDof> pos_cmd_indices_{};
    std::array<int, ArmDof> vel_cmd_indices_{};
    std::array<int, ArmDof> eff_cmd_indices_{};
    std::array<int, ArmDof> kp_cmd_indices_{};
    std::array<int, ArmDof> kd_cmd_indices_{};
    std::array<int, ArmDof> pos_state_indices_{};
    std::array<int, ArmDof> vel_state_indices_{};
    std::array<int, ArmDof> eff_state_indices_{};

    //gravity
    // Dynamics & model
    ArmDynamicsModel gravity_model_;
    std::string model_urdf_path_;
    std::string gravity_model_path_;
    std::array<double, ArmDof> gravity_gain_scale_{};
    bool compute_gravity_compensation();


private:
    void set_arm_mode_callback(
        const std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Request> request,
        std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Response> response);


    rclcpp::Service<engibot_arm_controller_interface::srv::SetArmMode>::SharedPtr set_mode_service_;

    std::atomic<ArmControlMode> requested_mode_{ArmControlMode::DisableMode};




};


}   //namesoace engibot_arm_controller


#endif