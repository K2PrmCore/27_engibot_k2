#include "gimbal_mit_controller/gimbal_mit_controller.hpp"

#include <chrono>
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

// ROS 接口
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

// 链式接口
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

// 生命周期
GimbalMitController::CallbackReturn GimbalMitController::declare_parameters()
{
    const std::string gain_section = "gimbal_mit_controller";
    const auto gain_defaults = mit::load_gain_defaults(gain_section);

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
        clear_reference_cache();
        reset_sequence_watermark(0);
        reset_authorization();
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
    discard_command(mit::SteadyClock::now());
    clear_reference_slots();
    enable_receiver_.clear();
    reset_authorization();
    reset_sequence_watermark(0);
}

void GimbalMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

// 参考、反馈与电机使能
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

void GimbalMitController::on_authorization_boundary(
    mit::TimePoint now, const Authorization & authorization)
{
    if (authorization.changed) {
        // 授权边界只清目标和使能状态，不推高 cleared_at_；
        // 连续未授权拍才通过 discard_command(now) 建立引用时间门槛。
        clear_reference_cache();
        if (authorization.epoch != 0 &&
            authorization.epoch != sequence_watermark_.epoch) {
            reset_sequence_watermark(authorization.epoch);
        }
    } else {
        discard_command(now);
    }
}

bool GimbalMitController::read_reference(
    mit::TimePoint now, const Authorization & authorization, Reference & reference)
{
    namespace ref = gimbal_reference;
    if (!is_in_chained_mode() || reference_interfaces_.size() != ref::count) {
        return false;
    }
    const double velocity = reference_interfaces_[ref::velocity];
    const double sec = reference_interfaces_[ref::command_received_sec];
    const double nsec = reference_interfaces_[ref::command_received_nsec];
    const double sequence_value = reference_interfaces_[ref::reference_sequence];
    const double epoch_value = reference_interfaces_[ref::enable_epoch];
    clear_reference_slots();

    // 缺拍只能在原命令接收时间和缓存时间两个时限内复用完整帧。
    const bool missing = std::isnan(epoch_value) && std::isnan(sequence_value) &&
        std::isnan(velocity) && std::isnan(sec) && std::isnan(nsec);
    if (!missing) {
        std::uint64_t sequence{}, epoch{};
        mit::TimePoint received_at{};
        if (!operator_command::is_exact_nonnegative_integer(epoch_value, epoch)) {
            return false;
        }
        if (epoch == 0) {
            // 显式释放只清目标和有效时间；合法递增的序号推进本轮已见最大值，
            // 重复、回退或非法序号保持不变。
            clear_reference_cache();
            if (operator_command::is_exact_nonnegative_integer(sequence_value, sequence) &&
                sequence >= 1) {
                if (sequence_watermark_.epoch != authorization.epoch) {
                    reset_sequence_watermark(authorization.epoch);
                }
                if (sequence > sequence_watermark_.sequence) {
                    sequence_watermark_.sequence = sequence;
                }
            }
            return false;
        }
        if (epoch != authorization.epoch) {
            // 错代参考只丢弃目标，不改变本授权代次已消费的序号水位。
            clear_reference_cache();
            return false;
        }
        if (sequence_watermark_.epoch != authorization.epoch) {
            reset_sequence_watermark(authorization.epoch);
        }
        if (!operator_command::is_exact_nonnegative_integer(sequence_value, sequence) ||
            sequence <= sequence_watermark_.sequence || !std::isfinite(velocity) ||
            std::abs(velocity) > 45.0 ||
            !ref::decode_stamp(sec, nsec, now, received_at) || received_at <= cleared_at_) {
            return false;
        }
        sequence_watermark_.sequence = sequence;
        reference_cache_.epoch = epoch;
        reference_cache_.accepted_at = now;
        reference_cache_.command_received_at = received_at;
        reference_cache_.reference.velocity[0] = velocity;
    }
    if (reference_cache_.epoch == 0 ||
        reference_cache_.epoch != authorization.epoch ||
        !mit::is_fresh(reference_cache_.accepted_at, now, reference_timeout_s_) ||
        !mit::is_fresh(reference_cache_.command_received_at, now, command_timeout_s_)) {
        return false;
    }
    reference = reference_cache_.reference;
    return true;
}

// 输出与复位
bool GimbalMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double, JointCommands & commands)
{
    if (action != mit::Action::Apply || reference.velocity[0] != 0.0) {
        hold_position_.reset();
    } else if (!hold_position_) {
        hold_position_ = feedback.joints[0].position;
    }
    if (action == mit::Action::Hold) {
        commands[0].position = feedback.joints[0].position;
        commands[0].enable = true;
    } else if (action == mit::Action::Apply) {
        commands[0].position = hold_position_.value_or(feedback.joints[0].position);
        commands[0].velocity = reference.velocity[0];
        commands[0].kp = hold_position_ ? gains_.kp[0] : 0.0;
        commands[0].kd = gains_.kd[0];
        commands[0].enable = true;
    }
    return true;
}

void GimbalMitController::on_command_error(mit::TimePoint now)
{
    discard_command(now);
    reset_authorization();
}

void GimbalMitController::clear_reference_cache()
{
    hold_position_.reset();
    // 只清参考缓存与有效时间；序号水位保留在 sequence_watermark_ 中。
    reference_cache_.epoch = 0;
    reference_cache_.accepted_at = {};
    reference_cache_.command_received_at = {};
    reference_cache_.reference = Reference{};
}

void GimbalMitController::discard_command(mit::TimePoint now)
{
    clear_reference_cache();
    clear_reference_slots();
    cleared_at_ = now;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GimbalMitController,
    controller_interface::ChainableControllerInterface)
