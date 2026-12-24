#include "gantry_controller/gantry_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace engibot_controller
{

namespace
{

constexpr std::array<const char *, 2> kJointNames{"gantry_x_joint", "gantry_y_joint"};

}  // namespace

GantryController::GantryController() = default;

GantryController::CallbackReturn GantryController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters({"gantry_x_joint", "gantry_y_joint"});
    auto_declare<double>("max_vx", 0.5);
    auto_declare<double>("max_vy", 0.5);
    auto_declare<std::vector<double>>("hold_kp", {0.0, 0.0});
    auto_declare<std::vector<double>>("hold_kd", {2.5, 2.5});
    auto_declare<std::vector<double>>("velocity_kd", {2.5, 2.5});
    return CallbackReturn::SUCCESS;
}

GantryController::CallbackReturn GantryController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    load_joints(node, &kJointNames);
    max_vx_ = node->get_parameter("max_vx").as_double();
    max_vy_ = node->get_parameter("max_vy").as_double();
    if (!std::isfinite(max_vx_) || max_vx_ <= 0.0 ||
        !std::isfinite(max_vy_) || max_vy_ <= 0.0) {
        throw std::invalid_argument("龙门参数 max_vx/max_vy 必须为有限正数");
    }
    hold_gains_ = load_joint_gains(node, "hold_kp", "hold_kd");
    velocity_kd_ = load_double_array(node, "velocity_kd", true);
    stop_mechanism();
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void GantryController::stop_mechanism()
{
    hold_.reset();
}

bool GantryController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.gantry_mode;
    return mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeHold ||
        mode == command_constants::kModeVelocity;
}

bool GantryController::on_enter_running(
    std::uint8_t mode, const CommandSnapshot &, const Feedback & feedback, double)
{
    if (mode == command_constants::kModeHold) {
        hold_.latch(feedback);
    } else {
        hold_.reset();
    }
    return true;
}

bool GantryController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double, JointCommands & commands)
{
    commands = {};
    if (mode == command_constants::kModeHold) {
        const auto & hold_position = hold_.latch(feedback);
        for (std::size_t i = 0; i < 2; ++i) {
            commands[i].position = hold_position[i];
            commands[i].velocity = 0.0;
            commands[i].kp = hold_gains_.kp[i];
            commands[i].kd = hold_gains_.kd[i];
            commands[i].enable = true;
        }
        return std::isfinite(commands[0].position) &&
            std::isfinite(commands[1].position);
    }
    if (mode == command_constants::kModeVelocity) {
        hold_.reset();
        const std::array<double, 2> target_velocity{
            std::clamp(snapshot.gantry_vx, -max_vx_, max_vx_),
            std::clamp(snapshot.gantry_vy, -max_vy_, max_vy_)};
        for (std::size_t i = 0; i < 2; ++i) {
            commands[i].position = feedback.joints[i].position;
            commands[i].velocity = target_velocity[i];
            commands[i].kp = 0.0;
            commands[i].kd = velocity_kd_[i];
            commands[i].enable = true;
        }
        return std::isfinite(commands[0].velocity) &&
            std::isfinite(commands[1].velocity);
    }
    return false;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GantryController, controller_interface::ControllerInterface)
