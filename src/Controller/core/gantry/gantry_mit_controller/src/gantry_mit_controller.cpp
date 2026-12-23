#include "gantry_mit_controller/gantry_mit_controller.hpp"

#include <cmath>
#include <exception>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "operator_command/operator_command.hpp"



namespace engibot_controller
{

// ROS interfaces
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

// Chainable interfaces
std::vector<std::string> GantryMitController::reference_names() const
{
    namespace ref = gantry_reference;
    std::vector<std::string> joint_names;
    joint_names.reserve(ref::joint_count);
    for (const auto & joint : joints_) {
        joint_names.push_back(joint.name);
    }
    return ref::names(joint_names);
}

bool GantryMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

// Lifecycle
GantryMitController::CallbackReturn GantryMitController::declare_parameters()
{
    const std::vector<std::string> default_joint_names(
        gantry_reference::joint_names.begin(), gantry_reference::joint_names.end());
    auto_declare("joints", default_joint_names);
    declare_timeout_parameters();
    auto_declare<std::string>("enable_topic", "/robot/enable");
    const auto gain_defaults = mit::load_gain_defaults("gantry_mit_controller");
    auto_declare<std::vector<double>>("mit_kp", gain_defaults.get_double_array("mit_kp"));
    auto_declare<std::vector<double>>("mit_kd", gain_defaults.get_double_array("mit_kd"));
    return CallbackReturn::SUCCESS;
}

GantryMitController::CallbackReturn GantryMitController::configure_controller()
{
    static_assert(gantry_reference::joint_names.size() == gantry_reference::joint_count);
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
            const double kp = mit_kp[joint_index];
            const double kd = mit_kd[joint_index];
            if (!std::isfinite(kp) || kp < 0.0 ||
                !std::isfinite(kd) || kd < 0.0) {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "mit_kp 和 mit_kd 必须为有限非负数");
                return CallbackReturn::ERROR;
            }
            gains_.kp[joint_index] = kp;
            gains_.kd[joint_index] = kd;
        }

        for (std::size_t joint_index = 0;
             joint_index < gantry_reference::joint_count; ++joint_index) {
            joints_[joint_index].name = configured_joint_names[joint_index];
        }

        enable_receiver_.reset();
        clear_reference_cache();
        reset_sequence_watermark(0);
        reset_authorization();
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
    clear_reference_cache();
    clear_reference_slots();
    reset_sequence_watermark(0);
    reset_authorization();
}

void GantryMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

// Reference, feedback and motor enable
bool GantryMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            gantry_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            gantry_reference::joint_count * mit::full_state_interface_names.size()) {
        RCLCPP_ERROR(
            get_node()->get_logger(), "接口数量异常：%zu 个命令接口和 %zu 个状态接口",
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

void GantryMitController::on_authorization_boundary(
    mit::TimePoint, const Authorization & authorization)
{
    clear_reference_cache();
    if (authorization.changed && authorization.epoch != 0 &&
        authorization.epoch != sequence_watermark_.epoch) {
        reset_sequence_watermark(authorization.epoch);
    }
}

bool GantryMitController::read_reference(
    mit::TimePoint now, const Authorization & authorization, Reference & reference)
{
    namespace ref = gantry_reference;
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
    const auto read_targets = [&](std::uint64_t accepted_epoch) {
        for (std::size_t joint_index = 0; joint_index < ref::joint_count; ++joint_index) {
            if (!std::isfinite(reference_interfaces_[ref::position(joint_index)]) ||
                !std::isfinite(reference_interfaces_[ref::velocity(joint_index)])) {
                return false;
            }
        }
        for (std::size_t joint_index = 0; joint_index < ref::joint_count; ++joint_index) {
            reference_cache_.reference.position[joint_index] =
                reference_interfaces_[ref::position(joint_index)];
            reference_cache_.reference.velocity[joint_index] =
                reference_interfaces_[ref::velocity(joint_index)];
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
            read_targets(epoch);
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

// Output and reset
bool GantryMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double, JointCommands & commands)
{
    for (std::size_t joint_index = 0;
         joint_index < gantry_reference::joint_count; ++joint_index) {
        if (action == mit::Action::Hold) {
            commands[joint_index].position = feedback.joints[joint_index].position;
            commands[joint_index].enable = true;
        } else if (action == mit::Action::Apply) {
            commands[joint_index].position = reference.position[joint_index];
            commands[joint_index].velocity = reference.velocity[joint_index];
            commands[joint_index].kp = gains_.kp[joint_index];
            commands[joint_index].kd = gains_.kd[joint_index];
            commands[joint_index].enable = true;
        }
    }
    return true;
}


void GantryMitController::on_command_error(mit::TimePoint)
{
    clear_reference_slots();
    clear_reference_cache();
    reset_authorization();
}

void GantryMitController::clear_reference_cache()
{
    // 只清参考缓存与有效时间；序号水位保留在 sequence_watermark_ 中。
    reference_cache_.epoch = 0;
    reference_cache_.accepted_at = {};
    reference_cache_.reference = Reference{};
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GantryMitController,
    controller_interface::ChainableControllerInterface)










