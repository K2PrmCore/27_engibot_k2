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

// ROS 接口
controller_interface::InterfaceConfiguration
SwerveMitController::command_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::command_interface_names);
}

controller_interface::InterfaceConfiguration
SwerveMitController::state_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::enable_state_interface_names);
}

// 链式接口
std::vector<std::string> SwerveMitController::reference_names() const
{
    namespace ref = swerve_reference;
    std::array<std::string, ref::joint_count> joint_names;
    for (std::size_t joint_index = 0; joint_index < ref::joint_count; ++joint_index) {
        joint_names[ref::effort(joint_index)] = joints_[joint_index].name;
    }
    return ref::names(joint_names);
}

bool SwerveMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

// 生命周期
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
    static_assert(swerve_reference::joint_names.size() == swerve_reference::joint_count,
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
        clear_reference_cache();
        reset_sequence_watermark(0);
        reset_authorization();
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
    clear_reference_cache();
    clear_reference_slots();
    reset_sequence_watermark(0);
    reset_authorization();
}

void SwerveMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

// 参考、反馈与电机使能
bool SwerveMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            swerve_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            swerve_reference::joint_count * mit::enable_state_interface_names.size()) {
        RCLCPP_ERROR(
            get_node()->get_logger(), "接口数量异常：%zu 个命令接口和 %zu 个状态接口",
            command_interfaces_.size(), state_interfaces_.size());
        return false;
    }

    std::string error;
    for (auto & joint : joints_) {
        if (!mit::bind_joint_interfaces(
                joint, command_interfaces_, state_interfaces_,
                mit::enable_state_interface_names, error)) {
            RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
            return false;
        }
    }
    return true;
}

void SwerveMitController::on_authorization_boundary(
    mit::TimePoint, const Authorization & authorization)
{
    clear_reference_cache();
    if (authorization.changed && authorization.epoch != 0 &&
        authorization.epoch != sequence_watermark_.epoch) {
        reset_sequence_watermark(authorization.epoch);
    }
}

bool SwerveMitController::read_reference(
    mit::TimePoint now, const Authorization & authorization, Reference & reference)
{
    namespace ref = swerve_reference;
    if (!is_in_chained_mode() || reference_interfaces_.size() != ref::count) {
        return false;
    }

    const double sequence_value = reference_interfaces_[ref::reference_sequence];
    const double epoch_value = reference_interfaces_[ref::enable_epoch];
    std::uint64_t sequence{}, epoch{};
    const bool sequence_valid = operator_command::is_exact_nonnegative_integer(
        sequence_value, sequence) && sequence >= 1;
    const bool epoch_valid = operator_command::is_exact_nonnegative_integer(epoch_value, epoch);

    if (epoch_valid && epoch == 0) {
        // 显式释放清目标和有效时间。
        clear_reference_cache();
        if (sequence_valid) {
            // 仅合法递增的序号推进本轮已见最大值。
            if (sequence_watermark_.epoch != authorization.epoch) {
                reset_sequence_watermark(authorization.epoch);
            }
            if (sequence > sequence_watermark_.sequence) {
                sequence_watermark_.sequence = sequence;
            }
        }
        clear_reference_slots();
        return false;
    }
    if (epoch_valid && epoch != authorization.epoch) {
        // 错代参考只丢弃目标，不改变本授权代次已消费的序号水位。
        clear_reference_cache();
        clear_reference_slots();
        return false;
    }
    const auto read_efforts = [&](std::uint64_t accepted_epoch) {
        for (std::size_t joint_index = 0; joint_index < ref::joint_count; ++joint_index) {
            if (!std::isfinite(reference_interfaces_[ref::effort(joint_index)])) {
                return false;
            }
        }
        for (std::size_t joint_index = 0; joint_index < ref::joint_count; ++joint_index) {
            reference_cache_.reference.effort[joint_index] =
                reference_interfaces_[ref::effort(joint_index)];
        }
        reference_cache_.epoch = accepted_epoch;
        reference_cache_.accepted_at = now;
        return true;
    };

    if (epoch_valid && sequence_valid) {
        if (sequence_watermark_.epoch != epoch) {
            reset_sequence_watermark(epoch);
        }
        if (sequence > sequence_watermark_.sequence) {
            sequence_watermark_.sequence = sequence;
            read_efforts(epoch);
        }
    }
    clear_reference_slots();

    if (!mit::is_fresh(reference_cache_.accepted_at, now, reference_timeout_s_) ||
        reference_cache_.epoch == 0 ||
        reference_cache_.epoch != authorization.epoch) {
        return false;
    }
    reference = reference_cache_.reference;
    return true;
}

// 输出与复位
bool SwerveMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback &,
    double, JointCommands & commands)
{
    // 仅输出力矩；position、velocity、kp 和 kd 保持零默认值。
    for (std::size_t joint_index = 0;
         joint_index < swerve_reference::joint_count; ++joint_index) {
        commands[joint_index].enable = action != mit::Action::Disable;
        commands[joint_index].effort =
            action == mit::Action::Apply ? reference.effort[joint_index] : 0.0;
    }
    return true;
}

void SwerveMitController::on_command_error(mit::TimePoint)
{
    clear_reference_slots();
    clear_reference_cache();
    reset_authorization();
}

void SwerveMitController::clear_reference_cache()
{
    // 只清参考缓存与有效时间；序号水位保留在 sequence_watermark_ 中。
    reference_cache_.epoch = 0;
    reference_cache_.accepted_at = {};
    reference_cache_.reference = Reference{};
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::SwerveMitController,
    controller_interface::ChainableControllerInterface)
