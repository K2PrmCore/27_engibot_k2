#include "swerve_mit_controller/swerve_mit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace engibot_controller
{
namespace
{

constexpr std::array swerve_joint_names{
    "front_left_wheel2steer_joint",
    "rear_left_wheel2steer_joint",
    "rear_right_wheel2steer_joint",
    "front_right_wheel2steer_joint",
    "front_left_steer2dummy_joint",
    "rear_left_steer2dummy_joint",
    "rear_right_steer2dummy_joint",
    "front_right_steer2dummy_joint"
};

constexpr std::array command_interface_names{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT,
    "kp", "kd", "enable"
};
constexpr std::array state_interface_names{"feedback_age", "error_label"};
constexpr char reference_sequence_name[] = "reference_sequence";
constexpr double no_reference = std::numeric_limits<double>::quiet_NaN();
constexpr double max_reference_sequence = 9007199254740991.0;  // 2^53 - 1

// DMMotor exports ERR_DISABLE and OK_ENABLE through error_label.
constexpr double feedback_disabled = 0.0;
constexpr double feedback_enabled = 1.0;

using SteadyClock = std::chrono::steady_clock;

bool is_fresh(
    SteadyClock::time_point received_at, SteadyClock::time_point now, double timeout_s)
{
    return received_at != SteadyClock::time_point{} && received_at <= now &&
        std::chrono::duration<double>(now - received_at).count() <= timeout_s;
}

template <typename Joints, std::size_t InterfaceCount>
controller_interface::InterfaceConfiguration make_interface_configuration(
    const Joints & joints, const std::array<const char *, InterfaceCount> & interface_names)
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    config.names.reserve(joints.size() * interface_names.size());
    for (const auto & joint : joints) {
        for (const char * interface_name : interface_names) {
            config.names.emplace_back(joint.name + "/" + interface_name);
        }
    }
    return config;
}

}  // namespace

SwerveMitController::CallbackReturn SwerveMitController::on_init()
{
    try {
        const std::vector<std::string> default_joint_names(
            swerve_joint_names.begin(), swerve_joint_names.end());
        auto_declare("joints", default_joint_names);
        auto_declare<double>("feedback_timeout_s", 0.1);
        auto_declare<double>("reference_timeout_s", 0.2);
        auto_declare<double>("enable_timeout_s", 0.2);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare parameters: %s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

SwerveMitController::CallbackReturn SwerveMitController::on_configure(
    const rclcpp_lifecycle::State &)
{
    static_assert(swerve_joint_names.size() == joint_count);
    const auto node = get_node();

    try {
        const auto configured_joint_names = node->get_parameter("joints").as_string_array();
        if (configured_joint_names.size() != joint_count) {
            RCLCPP_ERROR(
                node->get_logger(), "Expected %zu joint names, got %zu",
                joint_count, configured_joint_names.size());
            return CallbackReturn::ERROR;
        }

        for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
            if (configured_joint_names[joint_index] != swerve_joint_names[joint_index]) {
                RCLCPP_ERROR(
                    node->get_logger(), "Expected joints[%zu] to be %s, got %s",
                    joint_index, swerve_joint_names[joint_index],
                    configured_joint_names[joint_index].c_str());
                return CallbackReturn::ERROR;
            }
        }

        feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
        reference_timeout_s_ = node->get_parameter("reference_timeout_s").as_double();
        enable_timeout_s_ = node->get_parameter("enable_timeout_s").as_double();

        for (const double timeout_s : {feedback_timeout_s_, reference_timeout_s_, enable_timeout_s_}) {
            if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "feedback_timeout_s, reference_timeout_s and enable_timeout_s "
                    "must be finite and positive");
                return CallbackReturn::ERROR;
            }
        }

        for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
            joints_[joint_index].name = configured_joint_names[joint_index];
        }

        const auto subscriber_qos = rclcpp::QoS(1).reliable().durability_volatile();
        effort_reference_subscription_ =
            node->create_subscription<swerve_controller_interface::msg::SwerveEffortCommand>(
                "~/effort_reference", subscriber_qos,
                [this](const swerve_controller_interface::msg::SwerveEffortCommand & message) {
                    effort_reference_callback(message);
                });
        enable_subscription_ =
            node->create_subscription<swerve_controller_interface::msg::SwerveEnableRequest>(
                "~/enable_request", subscriber_qos,
                [this](const swerve_controller_interface::msg::SwerveEnableRequest & message) {
                    enable_callback(message);
                });
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "Failed to configure swerve MIT: %s", error.what());
        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

SwerveMitController::CallbackReturn SwerveMitController::on_activate(
    const rclcpp_lifecycle::State &)
{
    constexpr std::size_t reference_count = reference_sequence_index + 1;
    if (reference_interfaces_.size() != reference_count ||
        reference_interfaces_.capacity() < reference_count + joint_count) {
        RCLCPP_ERROR(get_node()->get_logger(), "The swerve reference interfaces were not exported");
        return CallbackReturn::ERROR;
    }
    if (!bind_joint_interfaces()) {
        return CallbackReturn::ERROR;
    }

    reference_interfaces_.resize(reference_count + joint_count, no_reference);
    on_set_chained_mode(is_in_chained_mode());
    write_commands(JointEfforts{}, false);
    return CallbackReturn::SUCCESS;
}

SwerveMitController::CallbackReturn SwerveMitController::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    write_commands(JointEfforts{}, false);
    on_set_chained_mode(is_in_chained_mode());
    reference_interfaces_.resize(reference_sequence_index + 1);
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveMitController::command_interface_configuration() const
{
    return make_interface_configuration(joints_, command_interface_names);
}

controller_interface::InterfaceConfiguration
SwerveMitController::state_interface_configuration() const
{
    return make_interface_configuration(joints_, state_interface_names);
}

std::vector<hardware_interface::CommandInterface>
SwerveMitController::on_export_reference_interfaces()
{
    constexpr std::size_t reference_count = reference_sequence_index + 1;

    // Humble checks the vector size at export. Reserve storage for the active
    // controller's accepted frame without moving the exported handles later.
    reference_interfaces_.reserve(reference_count + joint_count);
    reference_interfaces_.resize(reference_count, no_reference);

    const std::string controller_name = get_node()->get_name();
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(reference_count);
    for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
        interfaces.emplace_back(
            controller_name, joints_[joint_index].name + "/" + hardware_interface::HW_IF_EFFORT,
            &reference_interfaces_[joint_index]);
    }
    interfaces.emplace_back(
        controller_name, reference_sequence_name, &reference_interfaces_[reference_sequence_index]);

    return interfaces;
}

bool SwerveMitController::on_set_chained_mode(bool chained_mode)
{
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), no_reference);
    last_reference_sequence_ = -1.0;
    // In standalone mode, screen out topic samples cached before the switch.
    last_reference_at_ = chained_mode ? TimePoint{} : SteadyClock::now();
    return true;
}

SwerveMitController::ReturnType SwerveMitController::update_reference_from_subscribers()
{
    // Read the complete topic sample together with its receive time in write.
    return ReturnType::OK;
}

SwerveMitController::ReturnType SwerveMitController::update_and_write_commands(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    const auto now = SteadyClock::now();
    const auto enable_request = *enable_buffer_.readFromRT();

    JointEfforts effort{};
    const bool reference_valid = read_effort_reference(now, effort);
    bool all_enabled = false;
    const bool feedback_valid = read_feedback(all_enabled);
    const bool enable = enable_request.enable &&
        is_fresh(enable_request.received_at, now, enable_timeout_s_) &&
        reference_valid && feedback_valid;

    if (!enable || !all_enabled) {
        effort.fill(0.0);
    }
    write_commands(effort, enable);
    return ReturnType::OK;
}

bool SwerveMitController::bind_joint_interfaces()
{
    if (command_interfaces_.size() != joint_count * command_interface_names.size() ||
        state_interfaces_.size() != joint_count * state_interface_names.size()) {
        RCLCPP_ERROR(
            get_node()->get_logger(), "Unexpected interface counts: %zu commands and %zu states",
            command_interfaces_.size(), state_interfaces_.size());
        return false;
    }

    const auto bind = [this](
        const std::string & joint_name, const auto & interfaces, const auto & interface_names,
        const auto & indices)
    {
        for (std::size_t interface_index = 0; interface_index < interface_names.size(); ++interface_index) {
            const char * interface_name = interface_names[interface_index];
            const auto matches = [&](const auto & handle) {
                return handle.get_prefix_name() == joint_name &&
                    handle.get_interface_name() == interface_name;
            };
            const auto match = std::find_if(interfaces.begin(), interfaces.end(), matches);
            if (match == interfaces.end() ||
                std::find_if(match + 1, interfaces.end(), matches) != interfaces.end()) {
                RCLCPP_ERROR(
                    get_node()->get_logger(), "Expected a single interface named %s/%s",
                    joint_name.c_str(), interface_name);
                return false;
            }
            *indices[interface_index] = static_cast<int>(match - interfaces.begin());
        }
        return true;
    };

    for (auto & joint : joints_) {
        const std::array command_indices{
            &joint.position_command, &joint.velocity_command, &joint.effort_command,
            &joint.kp_command, &joint.kd_command, &joint.enable_command
        };
        const std::array state_indices{&joint.feedback_age_state, &joint.error_label_state};

        if (!bind(joint.name, command_interfaces_, command_interface_names, command_indices) ||
            !bind(joint.name, state_interfaces_, state_interface_names, state_indices)) {
            return false;
        }
    }
    return true;
}

bool SwerveMitController::read_effort_reference(TimePoint now, JointEfforts & effort)
{
    if (!is_in_chained_mode()) {
        const auto & received = *effort_reference_buffer_.readFromRT();
        if (received.received_at <= last_reference_at_ ||
            !is_fresh(received.received_at, now, reference_timeout_s_)) {
            return false;
        }
        effort = received.effort;
        return true;
    }

    constexpr std::size_t reference_count = reference_sequence_index + 1;
    if (reference_interfaces_.size() != reference_count + joint_count) {
        return false;
    }

    const auto reference_begin = reference_interfaces_.begin();
    const auto effort_end = reference_begin + reference_sequence_index;
    const auto accepted_effort = reference_begin + reference_count;
    const double reference_sequence = reference_interfaces_[reference_sequence_index];

    if (reference_sequence > last_reference_sequence_ &&
        reference_sequence <= max_reference_sequence &&
        std::trunc(reference_sequence) == reference_sequence) {
        last_reference_sequence_ = reference_sequence;
        if (std::all_of(reference_begin, effort_end, [](double joint_effort) { return std::isfinite(joint_effort); })) {
            std::copy(reference_begin, effort_end, accepted_effort);
            last_reference_at_ = now;
        }
    }

    // Consume the input slots. The producer writes all efforts and then the
    // sequence in one update. Only the accepted frame can be held across ticks.
    std::fill(reference_begin, accepted_effort, no_reference);
    if (!is_fresh(last_reference_at_, now, reference_timeout_s_)) {
        return false;
    }
    std::copy_n(accepted_effort, joint_count, effort.begin());
    return true;
}

bool SwerveMitController::read_feedback(bool & all_enabled) const
{
    all_enabled = true;
    for (const auto & joint : joints_) {
        const auto feedback_age_index = static_cast<std::size_t>(joint.feedback_age_state);
        const auto error_label_index = static_cast<std::size_t>(joint.error_label_state);
        if (feedback_age_index >= state_interfaces_.size() ||
            error_label_index >= state_interfaces_.size()) {
            all_enabled = false;
            return false;
        }

        const double feedback_age_s = state_interfaces_[feedback_age_index].get_value();
        const double error_label = state_interfaces_[error_label_index].get_value();
        if (!std::isfinite(feedback_age_s) || feedback_age_s < 0.0 ||
            feedback_age_s > feedback_timeout_s_ ||
            (error_label != feedback_disabled && error_label != feedback_enabled)) {
            all_enabled = false;
            return false;
        }
        all_enabled = all_enabled && error_label == feedback_enabled;
    }
    return true;
}

void SwerveMitController::write_commands(const JointEfforts & effort, bool enable)
{
    const auto write = [this](int index, double value) {
        const auto command_index = static_cast<std::size_t>(index);
        if (command_index < command_interfaces_.size()) {
            command_interfaces_[command_index].set_value(value);
        }
    };

    for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
        const auto & joint = joints_[joint_index];
        write(joint.position_command, 0.0);
        write(joint.velocity_command, 0.0);
        write(joint.effort_command, effort[joint_index]);
        write(joint.kp_command, 0.0);
        write(joint.kd_command, 0.0);
        write(joint.enable_command, enable ? 1.0 : 0.0);
    }
}

void SwerveMitController::effort_reference_callback(
    const swerve_controller_interface::msg::SwerveEffortCommand & message)
{
    ReceivedEffortCommand received;
    received.received_at = SteadyClock::now();
    std::array<bool, joint_count> received_joints{};

    for (std::size_t message_index = 0; message_index < joint_count; ++message_index) {
        const auto & joint_name = message.joint_names[message_index];
        const auto match = std::find(swerve_joint_names.begin(), swerve_joint_names.end(), joint_name);
        const double effort = message.effort[message_index];
        if (match == swerve_joint_names.end() || !std::isfinite(effort)) {
            return;
        }

        const auto joint_index = static_cast<std::size_t>(match - swerve_joint_names.begin());
        if (received_joints[joint_index]) {
            return;
        }
        received_joints[joint_index] = true;
        received.effort[joint_index] = effort;
    }

    effort_reference_buffer_.writeFromNonRT(received);
}

void SwerveMitController::enable_callback(
    const swerve_controller_interface::msg::SwerveEnableRequest & message)
{
    enable_buffer_.writeFromNonRT(ReceivedEnableRequest{message.enable, SteadyClock::now()});
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::SwerveMitController,
    controller_interface::ChainableControllerInterface)
