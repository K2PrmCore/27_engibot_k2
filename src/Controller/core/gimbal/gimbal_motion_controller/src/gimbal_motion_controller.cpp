#include "gimbal_motion_controller/gimbal_motion_controller.hpp"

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
GimbalMotionController::state_interface_configuration() const
{
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
        UpperJointStates<gimbal_reference::joint_count>::state_names(joint_names_)};
}

GimbalMotionController::CallbackReturn GimbalMotionController::declare_parameters()
{
    declare_command_parameters("gimbal_mit_controller");
    auto_declare<std::string>("joint", "gimbal_yaw_joint");
    auto_declare<double>("max_yaw_rate", 2.0);
    auto_declare<double>("feedback_timeout_s", input_interface::default_timeout_s());
    return CallbackReturn::SUCCESS;
}

GimbalMotionController::CallbackReturn GimbalMotionController::configure_controller()
{
    const auto node = get_node();
    joint_name_ = node->get_parameter("joint").as_string();
    max_yaw_rate_ = node->get_parameter("max_yaw_rate").as_double();
    feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
    const std::string command_error = read_command_parameters(node);
    if (joint_name_.empty()) {
        throw std::invalid_argument("云台参数 joint 不能为空");
    }
    if (!std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0 || max_yaw_rate_ > 45.0) {
        throw std::invalid_argument("云台参数 max_yaw_rate 必须为有限正数且不超过 45.0");
    }
    if (!std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0) {
        throw std::invalid_argument("云台参数 feedback_timeout_s 必须为有限正数");
    }
    if (!command_error.empty()) {
        throw std::invalid_argument(command_error);
    }
    joint_names_[0] = joint_name_;
    set_reference_names(GimbalMotionSpec::reference_names(joint_name_));
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

GimbalMotionController::CallbackReturn GimbalMotionController::activate_controller()
{
    stop_motion();
    if (!bind_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "云台状态接口不完整");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void GimbalMotionController::deactivate_controller()
{
    stop_motion();
}

void GimbalMotionController::cleanup_controller()
{
    stop_motion();
}

bool GimbalMotionController::bind_interfaces()
{
    return joint_states_.bind(state_interfaces_, joint_names_);
}

bool GimbalMotionController::read_feedback(
    std::array<double, gimbal_reference::joint_count> & position,
    std::array<double, gimbal_reference::joint_count> & velocity)
{
    return joint_states_.read(
        state_interfaces_, feedback_timeout_s_, position, velocity);
}

bool GimbalMotionController::read_target(
    const CommandContext & context, Target & target)
{
    const auto mode = operator_command::resolve_gimbal_mode(context.snapshot);
    if (context.boundary_changed || mode == operator_command::GimbalMode::Disabled) {
        stop_motion();
        return false;
    }
    target = Target{};
    target.hold = mode == operator_command::GimbalMode::Hold;
    target.yaw_rate = target.hold ? 0.0 : context.snapshot.gimbal_yaw_rate;
    return true;
}

bool GimbalMotionController::compute_reference(
    const CommandContext & context, const Target & target, Reference & reference)
{
    const double dt = context.dt;
    if (!std::isfinite(dt) || dt <= 0.0) {
        stop_motion();
        return false;
    }
    std::array<double, gimbal_reference::joint_count> position{};
    std::array<double, gimbal_reference::joint_count> velocity{};
    if (!read_feedback(position, velocity)) {
        stop_motion();
        return false;
    }
    if (target.hold) {
        // 保持模式在进入时锁存有效实测角；连续保持不重锁，避免缓慢漂移改变锁点。
        if (!hold_position_valid_) {
            hold_position_ = position[0];
            hold_position_valid_ = true;
        }
        reference.yaw_position = hold_position_;
        reference.yaw_rate = 0.0;
        return std::isfinite(reference.yaw_position);
    }
    // 速度模式下位置目标跟随实测角，下层保持纯速度语义（kp=0），切换时无位置突跳。
    hold_position_valid_ = false;
    hold_position_ = 0.0;
    reference.yaw_position = position[0];
    reference.yaw_rate = std::clamp(target.yaw_rate, -max_yaw_rate_, max_yaw_rate_);
    return std::isfinite(reference.yaw_position) && std::isfinite(reference.yaw_rate);
}

void GimbalMotionController::on_invalid_command()
{
    stop_motion();
}

void GimbalMotionController::stop_motion()
{
    hold_position_valid_ = false;
    hold_position_ = 0.0;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GimbalMotionController, controller_interface::ControllerInterface)
