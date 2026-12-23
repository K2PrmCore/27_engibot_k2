#include "gimbal_motion_controller/gimbal_motion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>

#include "operator_command/operator_command.hpp"

namespace engibot_controller
{

controller_interface::InterfaceConfiguration
GimbalMotionController::state_interface_configuration() const
{
    return {controller_interface::interface_configuration_type::NONE, {}};
}

GimbalMotionController::CallbackReturn GimbalMotionController::declare_parameters()
{
    declare_command_parameters("gimbal_mit_controller");
    auto_declare<std::string>("joint", "gimbal_yaw_joint");
    auto_declare<double>("max_yaw_rate", 2.0);
    return CallbackReturn::SUCCESS;
}

GimbalMotionController::CallbackReturn GimbalMotionController::configure_controller()
{
    const auto node = get_node();
    joint_name_ = node->get_parameter("joint").as_string();
    max_yaw_rate_ = node->get_parameter("max_yaw_rate").as_double();
    const std::string command_error = read_command_parameters(node);
    if (joint_name_.empty()) {
        throw std::invalid_argument("云台参数 joint 不能为空");
    }
    if (!std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0 || max_yaw_rate_ > 45.0) {
        throw std::invalid_argument("云台参数 max_yaw_rate 必须为有限正数且不超过 45.0");
    }
    if (!command_error.empty()) {
        throw std::invalid_argument(command_error);
    }
    set_reference_names(GimbalMotionSpec::reference_names(joint_name_));
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

bool GimbalMotionController::read_target(
    const CommandContext & context, Target & target)
{
    const auto mode = operator_command::resolve_gimbal_mode(context.snapshot);
    if (context.boundary_changed || mode == operator_command::GimbalMode::Disabled) {
        return false;
    }
    target.yaw_rate = mode == operator_command::GimbalMode::Hold ?
        0.0 : context.snapshot.gimbal_yaw_rate;
    target.received_at = context.snapshot.received_at;
    return true;
}

bool GimbalMotionController::compute_reference(
    const CommandContext &, const Target & target, Reference & reference)
{
    // 相对云台关节角速度（rad/s），包含已授权的零速度参考。
    reference.yaw_rate = std::clamp(target.yaw_rate, -max_yaw_rate_, max_yaw_rate_);
    reference.received_at = target.received_at;
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GimbalMotionController, controller_interface::ControllerInterface)
