#include "swerve_mit_controller/swerve_mit_controller.hpp"

#include <cmath>
#include <exception>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "operator_command/operator_command.hpp"

namespace engibot_controller
{

controller_interface::InterfaceConfiguration
SwerveMitController::command_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::command_interface_names);
}

controller_interface::InterfaceConfiguration
SwerveMitController::state_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::full_state_interface_names);
}

std::vector<std::string> SwerveMitController::reference_names() const
{
    std::array<std::string, swerve_reference::joint_count> joint_names;
    for (std::size_t joint_index = 0;
         joint_index < swerve_reference::joint_count; ++joint_index) {
        joint_names[swerve_reference::effort(joint_index)] = joints_[joint_index].name;
    }
    return swerve_reference::names(joint_names);
}

bool SwerveMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

SwerveMitController::CallbackReturn SwerveMitController::declare_parameters()
{
    const std::vector<std::string> default_joint_names(
        swerve_reference::joint_names.begin(), swerve_reference::joint_names.end());
    auto_declare("joints", default_joint_names);
    declare_timeout_parameters();
    auto_declare<std::string>("enable_topic", "/robot/enable");
    return CallbackReturn::SUCCESS;
}

SwerveMitController::CallbackReturn SwerveMitController::configure_controller()
{
    static_assert(
        swerve_reference::joint_names.size() == swerve_reference::joint_count,
        "底盘固定关节名表长度必须与关节数一致");
    const auto node = get_node();
    try {
        const auto configured_joint_names = node->get_parameter("joints").as_string_array();
        if (configured_joint_names.size() != swerve_reference::joint_count) {
            RCLCPP_ERROR(
                node->get_logger(), "预期 %zu 个关节名，实际为 %zu",
                swerve_reference::joint_count, configured_joint_names.size());
            return CallbackReturn::ERROR;
        }
        for (std::size_t joint_index = 0;
             joint_index < swerve_reference::joint_count; ++joint_index) {
            if (configured_joint_names[joint_index] !=
                swerve_reference::joint_names[joint_index]) {
                RCLCPP_ERROR(
                    node->get_logger(), "预期 joints[%zu] 为 %s，实际为 %s",
                    joint_index, swerve_reference::joint_names[joint_index],
                    configured_joint_names[joint_index].c_str());
                return CallbackReturn::ERROR;
            }
        }
        const auto enable_topic = node->get_parameter("enable_topic").as_string();
        if (enable_topic.empty()) {
            RCLCPP_ERROR(node->get_logger(), "enable_topic 无效");
            return CallbackReturn::ERROR;
        }
        if (!read_timeout_parameters()) {
            return CallbackReturn::ERROR;
        }
        for (std::size_t joint_index = 0;
             joint_index < swerve_reference::joint_count; ++joint_index) {
            joints_[joint_index].name = configured_joint_names[joint_index];
        }
        enable_receiver_.reset();
        reset_controller_state();
        enable_receiver_.configure(node, enable_topic, operator_command::Channel::Swerve);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "底盘 MIT 配置失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

SwerveMitController::CallbackReturn SwerveMitController::activate_controller()
{
    if (reference_interfaces_.size() != swerve_reference::count) {
        RCLCPP_ERROR(get_node()->get_logger(), "底盘参考接口未导出");
        return CallbackReturn::ERROR;
    }
    if (!bind_joint_interfaces()) {
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void SwerveMitController::reset_controller()
{
    enable_receiver_.clear();
    reset_controller_state();
}

void SwerveMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

bool SwerveMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            swerve_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            swerve_reference::joint_count * mit::full_state_interface_names.size()) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "接口数量异常：%zu 个命令接口和 %zu 个状态接口",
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

SwerveMitController::ReferenceDecodeResult SwerveMitController::decode_reference(
    mit::TimePoint, const Authorization &, const Frame & frame, Reference & reference)
{
    for (std::size_t joint_index = 0;
         joint_index < swerve_reference::joint_count; ++joint_index) {
        const double effort = frame[swerve_reference::effort(joint_index)];
        if (!std::isfinite(effort)) {
            return ReferenceDecodeResult::Rejected;
        }
        reference.effort[joint_index] = effort;
    }
    return ReferenceDecodeResult::Accepted;
}

bool SwerveMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback &,
    double, JointCommands & commands)
{
    for (std::size_t joint_index = 0;
         joint_index < swerve_reference::joint_count; ++joint_index) {
        commands[joint_index].enable = action != mit::Action::Disable;
        commands[joint_index].effort =
            action == mit::Action::Apply ? reference.effort[joint_index] : 0.0;
    }
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::SwerveMitController,
    controller_interface::ChainableControllerInterface)
