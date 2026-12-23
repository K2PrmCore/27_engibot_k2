#ifndef GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_
#define GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_

#include <array>
#include <string>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "engibot_controller_base/upper_joint_states.hpp"
#include "gimbal_mit_controller/gimbal_reference.hpp"
#include "gimbal_motion_controller/gimbal_motion_spec.hpp"

namespace engibot_controller
{

class GimbalMotionController final :
    public MotionControllerBase<GimbalMotionSpec>
{
public:
    using Base = MotionControllerBase<GimbalMotionSpec>;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

private:
    using Target = Base::Target;
    using Reference = Base::Reference;
    using CommandContext = Base::CommandContext;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void deactivate_controller() override;
    void cleanup_controller() override;
    bool bind_interfaces();
    bool read_feedback(
        std::array<double, gimbal_reference::joint_count> & position,
        std::array<double, gimbal_reference::joint_count> & velocity);
    bool read_target(
        const CommandContext & context, Target & target) override;
    bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) override;
    void on_invalid_command() override;
    void stop_motion();

    std::string joint_name_;
    std::array<std::string, gimbal_reference::joint_count> joint_names_{};
    double max_yaw_rate_{2.0};
    double feedback_timeout_s_{};
    UpperJointStates<gimbal_reference::joint_count> joint_states_;
    bool hold_position_valid_{false};
    double hold_position_{0.0};
};

}  // namespace engibot_controller

#endif  // GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_
