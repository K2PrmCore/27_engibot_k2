#include "gantry_mit_controller/gantry_mit_controller.hpp"

#include <algorithm>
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
GantryMitController::command_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::command_interface_names);
}

controller_interface::InterfaceConfiguration
GantryMitController::state_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::full_state_interface_names);
}

std::vector<std::string> GantryMitController::reference_names() const
{
    std::vector<std::string> joint_names;
    joint_names.reserve(gantry_reference::joint_count);
    for (const auto & joint : joints_) {
        joint_names.push_back(joint.name);
    }
    return gantry_reference::names(joint_names);
}

bool GantryMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

GantryMitController::CallbackReturn GantryMitController::declare_parameters()
{
    const auto gain_defaults = mit::load_gain_defaults("gantry_mit_controller");
    const std::vector<std::string> default_joint_names(
        gantry_reference::joint_names.begin(), gantry_reference::joint_names.end());
    auto_declare("joints", default_joint_names);
    declare_timeout_parameters();
    auto_declare<std::string>("enable_topic", "/robot/enable");
    auto_declare<std::vector<double>>("mit_kp", gain_defaults.get_double_array("mit_kp"));
    auto_declare<std::vector<double>>("mit_kd", gain_defaults.get_double_array("mit_kd"));
    return CallbackReturn::SUCCESS;
}

GantryMitController::CallbackReturn GantryMitController::configure_controller()
{
    static_assert(
        gantry_reference::joint_names.size() == gantry_reference::joint_count,
        "龙门固定关节名表长度必须与关节数一致");
    const auto node = get_node();
    try {
        const auto configured_joint_names = node->get_parameter("joints").as_string_array();
        if (configured_joint_names.size() != gantry_reference::joint_count) {
            RCLCPP_ERROR(
                node->get_logger(), "预期 %zu 个关节名，实际为 %zu",
                gantry_reference::joint_count, configured_joint_names.size());
            return CallbackReturn::ERROR;
        }
        for (std::size_t joint_index = 0;
             joint_index < gantry_reference::joint_count; ++joint_index) {
            if (configured_joint_names[joint_index] !=
                gantry_reference::joint_names[joint_index]) {
                RCLCPP_ERROR(
                    node->get_logger(), "预期 joints[%zu] 为 %s，实际为 %s",
                    joint_index, gantry_reference::joint_names[joint_index],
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
        const auto mit_kp = node->get_parameter("mit_kp").as_double_array();
        const auto mit_kd = node->get_parameter("mit_kd").as_double_array();
        if (mit_kp.size() != gantry_reference::joint_count ||
            mit_kd.size() != gantry_reference::joint_count) {
            RCLCPP_ERROR(
                node->get_logger(),
                "mit_kp 和 mit_kd 必须各包含 %zu 个值，实际为 %zu 和 %zu",
                gantry_reference::joint_count, mit_kp.size(), mit_kd.size());
            return CallbackReturn::ERROR;
        }
        for (std::size_t joint_index = 0;
             joint_index < gantry_reference::joint_count; ++joint_index) {
            if (!std::isfinite(mit_kp[joint_index]) || mit_kp[joint_index] < 0.0 ||
                !std::isfinite(mit_kd[joint_index]) || mit_kd[joint_index] < 0.0) {
                RCLCPP_ERROR(
                    node->get_logger(), "mit_kp 和 mit_kd 必须为有限非负数");
                return CallbackReturn::ERROR;
            }
            gains_.kp[joint_index] = mit_kp[joint_index];
            gains_.kd[joint_index] = mit_kd[joint_index];
        }
        for (std::size_t joint_index = 0;
             joint_index < gantry_reference::joint_count; ++joint_index) {
            joints_[joint_index].name = configured_joint_names[joint_index];
        }
        enable_receiver_.reset();
        reset_controller_state();
        enable_receiver_.configure(node, enable_topic, operator_command::Channel::Gantry);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "龙门架 MIT 配置失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

GantryMitController::CallbackReturn GantryMitController::activate_controller()
{
    if (reference_interfaces_.size() != gantry_reference::count) {
        RCLCPP_ERROR(get_node()->get_logger(), "龙门架参考接口未导出");
        return CallbackReturn::ERROR;
    }
    if (!bind_joint_interfaces()) {
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void GantryMitController::reset_controller()
{
    enable_receiver_.clear();
    reset_controller_state();
}

void GantryMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

bool GantryMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            gantry_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            gantry_reference::joint_count * mit::full_state_interface_names.size()) {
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

GantryMitController::ReferenceDecodeResult GantryMitController::decode_reference(
    mit::TimePoint, const Authorization &, const Frame & frame, Reference & reference)
{
    for (std::size_t joint = 0; joint < gantry_reference::joint_count; ++joint) {
        const double position = frame[gantry_reference::position(joint)];
        const double velocity = frame[gantry_reference::velocity(joint)];
        if (!std::isfinite(position) || !std::isfinite(velocity)) {
            return ReferenceDecodeResult::Rejected;
        }
        reference.position[joint] = position;
        reference.velocity[joint] = velocity;
    }
    return ReferenceDecodeResult::Accepted;
}

bool GantryMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double, JointCommands & commands)
{
    for (std::size_t joint = 0; joint < gantry_reference::joint_count; ++joint) {
        if (action == mit::Action::Hold) {
            commands[joint].position = feedback.joints[joint].position;
            commands[joint].enable = true;
        } else if (action == mit::Action::Apply) {
            commands[joint].position = reference.position[joint];
            commands[joint].velocity = reference.velocity[joint];
            commands[joint].kp = gains_.kp[joint];
            commands[joint].kd = gains_.kd[joint];
            commands[joint].enable = true;
        }
    }
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GantryMitController,
    controller_interface::ChainableControllerInterface)
