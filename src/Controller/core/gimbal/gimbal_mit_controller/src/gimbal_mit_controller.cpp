#include "gimbal_mit_controller/gimbal_mit_controller.hpp"

#include <cmath>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "operator_command/operator_command.hpp"

namespace engibot_controller
{

controller_interface::InterfaceConfiguration
GimbalMitController::command_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::command_interface_names);
}

controller_interface::InterfaceConfiguration
GimbalMitController::state_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::full_state_interface_names);
}

std::vector<std::string> GimbalMitController::reference_names() const
{
    return gimbal_reference::names(joints_[0].name);
}

bool GimbalMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

GimbalMitController::CallbackReturn GimbalMitController::declare_parameters()
{
    const auto gain_defaults = mit::load_gain_defaults("gimbal_mit_controller");
    auto_declare<std::string>("joint", "gimbal_yaw_joint");
    declare_timeout_parameters();
    auto_declare<std::string>("enable_topic", "/robot/enable");
    auto_declare<double>("mit_kp", gain_defaults.get_double("mit_kp"));
    auto_declare<double>("mit_kd", gain_defaults.get_double("mit_kd"));
    return CallbackReturn::SUCCESS;
}

GimbalMitController::CallbackReturn GimbalMitController::configure_controller()
{
    const auto node = get_node();
    try {
        joints_[0].name = node->get_parameter("joint").as_string();
        const auto enable_topic = node->get_parameter("enable_topic").as_string();
        if (joints_[0].name.empty() || enable_topic.empty()) {
            throw std::invalid_argument("关节或 enable_topic 无效");
        }
        gains_.kd[0] = node->get_parameter("mit_kd").as_double();
        gains_.kp[0] = node->get_parameter("mit_kp").as_double();
        if (!std::isfinite(gains_.kp[0]) || gains_.kp[0] <= 0.0 || gains_.kp[0] > 500.0) {
            throw std::invalid_argument("保持位置需要 0 < mit_kp <= 500");
        }
        if (!read_timeout_parameters()) {
            return CallbackReturn::ERROR;
        }
        if (!std::isfinite(gains_.kd[0]) || gains_.kd[0] < 0.0 || gains_.kd[0] > 5.0) {
            throw std::invalid_argument("mit_kd 超出协议范围");
        }
        enable_receiver_.reset();
        reset_controller_state();
        enable_receiver_.configure(
            node, enable_topic, operator_command::Channel::Gimbal);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "云台 MIT 配置失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

GimbalMitController::CallbackReturn GimbalMitController::activate_controller()
{
    if (reference_interfaces_.size() != gimbal_reference::count) {
        RCLCPP_ERROR(get_node()->get_logger(), "云台参考接口未导出");
        return CallbackReturn::ERROR;
    }
    if (!bind_joint_interfaces()) {
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void GimbalMitController::reset_controller()
{
    enable_receiver_.clear();
    reset_controller_state();
}

void GimbalMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

bool GimbalMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            gimbal_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            gimbal_reference::joint_count * mit::full_state_interface_names.size()) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "预期 %zu 个命令接口和 %zu 个状态接口，关节 %s，实际为 %zu 和 %zu",
            mit::command_interface_names.size(), mit::full_state_interface_names.size(),
            joints_[0].name.c_str(),
            command_interfaces_.size(), state_interfaces_.size());
        return false;
    }
    std::string error;
    for (auto & joint : joints_) {
        if (!mit::bind_joint_interfaces(
                joint, command_interfaces_, state_interfaces_,
                mit::full_state_interface_names, error)) {
            RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
            return false;
        }
    }
    return true;
}

GimbalMitController::ReferenceDecodeResult GimbalMitController::decode_reference(
    mit::TimePoint, const Authorization &, const Frame & frame, Reference & reference)
{
    const double position = frame[gimbal_reference::position];
    const double velocity = frame[gimbal_reference::velocity];
    if (!std::isfinite(position) || !std::isfinite(velocity) ||
        std::abs(velocity) > 45.0) {
        return ReferenceDecodeResult::Rejected;
    }
    reference.position[0] = position;
    reference.velocity[0] = velocity;
    return ReferenceDecodeResult::Accepted;
}

bool GimbalMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double, JointCommands & commands)
{
    commands = {};
    if (action == mit::Action::Hold) {
        // 等待使能确认时只写实测角与 enable，不提前施加位置增益。
        commands[0].position = feedback.joints[0].position;
        commands[0].enable = true;
    } else if (action == mit::Action::Apply) {
        const bool position_hold = reference.velocity[0] == 0.0;
        commands[0].position = reference.position[0];
        commands[0].velocity = reference.velocity[0];
        commands[0].kp = position_hold ? gains_.kp[0] : 0.0;
        commands[0].kd = gains_.kd[0];
        commands[0].enable = true;
    }
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GimbalMitController,
    controller_interface::ChainableControllerInterface)
