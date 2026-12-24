#include "gimbal_controller/gimbal_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace engibot_controller
{

GimbalController::GimbalController() = default;

GimbalController::CallbackReturn GimbalController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters({"gimbal_yaw_joint"});
    auto_declare<double>("max_yaw_rate", 2.0);
    auto_declare<std::vector<double>>("hold_kp", {20.0});
    auto_declare<std::vector<double>>("hold_kd", {5.0});
    auto_declare<std::vector<double>>("velocity_kd", {5.0});
    return CallbackReturn::SUCCESS;
}

GimbalController::CallbackReturn GimbalController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    load_joints(node);
    max_yaw_rate_ = node->get_parameter("max_yaw_rate").as_double();
    hold_gains_ = load_joint_gains(node, "hold_kp", "hold_kd");
    velocity_kd_ = load_double_array(node, "velocity_kd", true);
    if (!std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0 || max_yaw_rate_ > 45.0) {
        throw std::invalid_argument("云台参数 max_yaw_rate 必须为有限正数且不超过 45.0");
    }
    if (hold_gains_.kp[0] <= 0.0 || hold_gains_.kp[0] > 500.0) {
        throw std::invalid_argument("云台保持位置需要 0 < hold_kp <= 500");
    }
    if (hold_gains_.kd[0] > 5.0 || velocity_kd_[0] > 5.0) {
        throw std::invalid_argument("云台 hold_kd/velocity_kd 超出协议范围");
    }
    stop_mechanism();
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void GimbalController::stop_mechanism()
{
    hold_.reset();
}

bool GimbalController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.gimbal_mode;
    return mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeHold ||
        mode == command_constants::kModeVelocity;
}

bool GimbalController::on_enter_running(
    std::uint8_t mode, const CommandSnapshot &, const Feedback & feedback, double)
{
    if (mode == command_constants::kModeHold) {
        hold_.latch(feedback);
    } else {
        hold_.reset();
    }
    return true;
}

bool GimbalController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double, JointCommands & commands)
{
    commands = {};
    if (mode == command_constants::kModeHold) {
        commands[0].position = hold_.latch(feedback)[0];
        commands[0].velocity = 0.0;
        commands[0].kp = hold_gains_.kp[0];
        commands[0].kd = hold_gains_.kd[0];
        commands[0].enable = true;
        return std::isfinite(commands[0].position);
    }
    if (mode == command_constants::kModeVelocity) {
        hold_.reset();
        commands[0].position = feedback.joints[0].position;
        commands[0].velocity =
            std::clamp(snapshot.gimbal_yaw_rate, -max_yaw_rate_, max_yaw_rate_);
        commands[0].kp = 0.0;
        commands[0].kd = velocity_kd_[0];
        commands[0].enable = true;
        return std::isfinite(commands[0].position) && std::isfinite(commands[0].velocity);
    }
    return false;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GimbalController, controller_interface::ControllerInterface)
