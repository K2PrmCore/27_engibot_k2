#ifndef GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_CONTROLLER_HPP_
#define GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_CONTROLLER_HPP_

#include <array>
#include <string>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "engibot_controller_base/upper_joint_states.hpp"
#include "gantry_mit_controller/gantry_reference.hpp"
#include "gantry_motion_controller/gantry_motion_spec.hpp"

namespace engibot_controller
{

class GantryMotionController final :
    public MotionControllerBase<GantryMotionSpec>
{
public:
    using Base = MotionControllerBase<GantryMotionSpec>;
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
    bool read_target(
        const CommandContext & context, Target & target) override;
    bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) override;
    void on_invalid_command() override;
    void stop_motion();

    std::array<std::string, gantry_reference::joint_count> joint_names_{};
    double feedback_timeout_s_{};
    double max_vx_{};
    double max_vy_{};
    UpperJointStates<gantry_reference::joint_count> joint_states_;
    std::array<double, gantry_reference::joint_count> hold_position_{};
    bool hold_position_valid_{false};
};

}  // namespace engibot_controller

#endif  // GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_CONTROLLER_HPP_
