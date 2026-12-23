#include "gantry_motion_controller/gantry_motion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include "input_interface/timeouts.hpp"
#include "operator_command/operator_command.hpp"

namespace engibot_controller
{

controller_interface::InterfaceConfiguration
GantryMotionController::state_interface_configuration() const
{
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
        UpperJointStates<gantry_reference::joint_count>::state_names(joint_names_)};
}

GantryMotionController::CallbackReturn GantryMotionController::declare_parameters()
{
    declare_command_parameters("gantry_mit_controller");
    auto_declare<double>("feedback_timeout_s", input_interface::default_timeout_s());
    auto_declare<double>("max_vx", 0.5);
    auto_declare<double>("max_vy", 0.5);
    return CallbackReturn::SUCCESS;
}

GantryMotionController::CallbackReturn GantryMotionController::configure_controller()
{
    const auto node = get_node();
    const std::string command_error = read_command_parameters(node);
    feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
    max_vx_ = node->get_parameter("max_vx").as_double();
    max_vy_ = node->get_parameter("max_vy").as_double();
    if (!std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0) {
        throw std::invalid_argument("龙门参数 feedback_timeout_s 必须为有限正数");
    }
    if (!std::isfinite(max_vx_) || max_vx_ <= 0.0 ||
        !std::isfinite(max_vy_) || max_vy_ <= 0.0) {
        throw std::invalid_argument("龙门参数 max_vx/max_vy 必须为有限正数");
    }
    if (!command_error.empty()) {
        throw std::invalid_argument(command_error);
    }
    for (std::size_t joint = 0; joint < gantry_reference::joint_count; ++joint) {
        joint_names_[joint] = gantry_reference::joint_names[joint];
    }
    set_reference_names(GantryMotionSpec::reference_names());
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

GantryMotionController::CallbackReturn GantryMotionController::activate_controller()
{
    stop_motion();
    if (!bind_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "龙门状态接口不完整");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void GantryMotionController::deactivate_controller()
{
    stop_motion();
}

void GantryMotionController::cleanup_controller()
{
    stop_motion();
}

bool GantryMotionController::bind_interfaces()
{
    return joint_states_.bind(state_interfaces_, joint_names_);
}

void GantryMotionController::on_invalid_command()
{
    stop_motion();
}

bool GantryMotionController::read_target(
    const CommandContext & context, Target & target)
{
    const auto mode = operator_command::resolve_gantry_mode(context.snapshot);
    if (context.boundary_changed || mode == operator_command::GantryMode::Disabled) {
        stop_motion();
        return false;
    }
    target = Target{};
    if (mode == operator_command::GantryMode::Lock) {
        target.hold = true;
        return true;
    }
    target.velocity[0] = context.snapshot.gantry_vx_ratio * max_vx_;
    target.velocity[1] = context.snapshot.gantry_vy_ratio * max_vy_;
    return true;
}

bool GantryMotionController::compute_reference(
    const CommandContext & context, const Target & target, Reference & reference)
{
    const double dt = context.dt;
    if (!std::isfinite(dt) || dt <= 0.0) {
        stop_motion();
        return false;
    }
    std::array<double, gantry_reference::joint_count> position{};
    std::array<double, gantry_reference::joint_count> velocity{};
    if (!joint_states_.read(
            state_interfaces_, feedback_timeout_s_, position, velocity)) {
        stop_motion();
        return false;
    }
    if (target.hold) {
        if (!hold_position_valid_) {
            hold_position_ = position;
            hold_position_valid_ = true;
        }
        reference.position = hold_position_;
        reference.velocity.fill(0.0);
        return true;
    }
    hold_position_valid_ = false;
    // 速度模式下位置参考跟随实测角，避免配置了位置增益时把轴拉向 0。
    reference.position = position;
    reference.velocity[0] = std::clamp(target.velocity[0], -max_vx_, max_vx_);
    reference.velocity[1] = std::clamp(target.velocity[1], -max_vy_, max_vy_);
    if (!std::isfinite(reference.velocity[0]) || !std::isfinite(reference.velocity[1])) {
        stop_motion();
        return false;
    }
    return true;
}

void GantryMotionController::stop_motion()
{
    hold_position_valid_ = false;
    hold_position_.fill(0.0);
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GantryMotionController, controller_interface::ControllerInterface)
