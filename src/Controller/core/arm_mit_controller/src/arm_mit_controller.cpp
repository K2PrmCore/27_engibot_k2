#include "arm_mit_controller/arm_mit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace engibot_arm_controller {
namespace {

using ReturnType = controller_interface::return_type;

constexpr std::array command_interface_names{
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT, "kp", "kd", "enable"
};
constexpr std::array state_interface_names{
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT, "feedback_age", "error_label"
};

static_assert(ArmDof == ArmDynamicsModel::kDof);
constexpr std::size_t reference_sequence_index = ArmDof * 2;
constexpr std::size_t reference_count = reference_sequence_index + 1;
constexpr double no_reference = std::numeric_limits<double>::quiet_NaN();
constexpr double feedback_disabled = 0.0;
constexpr double feedback_enabled = 1.0;

template <std::size_t N>
controller_interface::InterfaceConfiguration make_interface_configuration(
    const std::vector<std::string> & joints, const std::array<const char *, N> & names)
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    config.names.reserve(joints.size() * names.size());
    for (const auto & joint : joints) {
        for (const auto * name : names) {
            config.names.emplace_back(joint + "/" + name);
        }
    }
    return config;
}

}  // namespace

CallbackReturn ArmMitController::on_init()
{
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<double>("feedback_timeout_s", 0.1);
    auto_declare<double>("reference_timeout_s", 0.2);
    auto_declare<double>("enable_timeout_s", 0.2);

    auto_declare<std::vector<double>>("locking_kp", {});
    auto_declare<std::vector<double>>("locking_kd", {});

    auto_declare<std::vector<double>>("tracking_kp", {});
    auto_declare<std::vector<double>>("tracking_kd", {});

    auto_declare<std::vector<double>>("gravity_gains", {});
    auto_declare<std::vector<double>>("gravity_kd", {});

    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<std::string>("gravity_model_path", "");

    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_configure(const rclcpp_lifecycle::State &)
{
    joint_names_ = get_node()->get_parameter("joints").as_string_array();

    if (joint_names_.size() != ArmDof) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Parameter joints must contain %zu names, got %zu",
            ArmDof, joint_names_.size());
        return CallbackReturn::ERROR;
    }
    for (auto it = joint_names_.begin(); it != joint_names_.end(); ++it) {
        if (it->empty() || *it == "effector_joint" ||
            std::find(joint_names_.begin(), it, *it) != it) {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid or duplicate arm joint: %s", it->c_str());
            return CallbackReturn::ERROR;
        }
    }

    feedback_timeout_s_ = get_node()->get_parameter("feedback_timeout_s").as_double();
    reference_timeout_s_ = get_node()->get_parameter("reference_timeout_s").as_double();
    enable_timeout_s_ = get_node()->get_parameter("enable_timeout_s").as_double();
    for (const double timeout_s : {feedback_timeout_s_, reference_timeout_s_, enable_timeout_s_}) {
        if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Arm timeouts must be finite and positive");
            return CallbackReturn::ERROR;
        }
    }

    model_urdf_path_ = get_node()->get_parameter("model_urdf_path").as_string();
    gravity_model_path_ = get_node()->get_parameter("gravity_model_path").as_string();
    try {
        if (model_urdf_path_.empty()) {
            model_urdf_path_ = ament_index_cpp::get_package_share_directory("engibot_description")
                + "/urdf/engibot_arm_dynamic.urdf";
        }
        if (gravity_model_path_.empty()) {
            gravity_model_path_ = ament_index_cpp::get_package_share_directory("arm_dynamics")
                + "/config/engibot_arm_dynamic_config.yaml";
        }
    } catch (const std::exception & exception) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to resolve package share: %s", exception.what());
        return CallbackReturn::ERROR;
    }

    std::string model_error;
    if (!gravity_model_.initialize(
        model_urdf_path_, gravity_model_path_, joint_names_, model_error))
    {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize gravity model: %s", model_error.c_str());
        return CallbackReturn::ERROR;
    }

    auto read_six = [this](
        const std::string & parameter_name,
        std::array<double, ArmDof> & output) -> bool
    {
        const auto values =
            get_node()->get_parameter(parameter_name).as_double_array();

        if (values.size() != ArmDof) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Parameter %s must contain %zu values, got %zu",
                parameter_name.c_str(), ArmDof, values.size());
            return false;
        }

        if (!std::all_of(values.begin(), values.end(),
            [](double value) { return std::isfinite(value); })) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Parameter %s contains NaN or Inf",
                parameter_name.c_str());
            return false;
        }

        std::copy(values.begin(), values.end(), output.begin());
        return true;
    };

    JointGains locking_gains{};
    JointGains tracking_gains{};
    JointGains gravity_gains{};

    if (!read_six("locking_kp", locking_gains.kp) ||
        !read_six("locking_kd", locking_gains.kd) ||
        !read_six("tracking_kp", tracking_gains.kp) ||
        !read_six("tracking_kd", tracking_gains.kd) ||
        !read_six("gravity_kd", gravity_gains.kd)) {
        return CallbackReturn::ERROR;
    }

    gravity_gains.kp.fill(0.0);

    if (!read_six("gravity_gains", gravity_gains_)) {
        return CallbackReturn::ERROR;
    }

    locking_mode_.configure(locking_gains);
    tracking_mode_.configure(tracking_gains);
    gravity_mode_.configure(gravity_gains);

    set_mode_service_ = get_node()->create_service<SetArmMode>(
        "~/set_mode",
        [this](const std::shared_ptr<SetArmMode::Request> request,
            std::shared_ptr<SetArmMode::Response> response) {
            set_arm_mode_callback(request, response);
        });
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_activate(const rclcpp_lifecycle::State &)
{
    // 即使尚无反馈或绑定失败，也先清掉借到的全部命令。
    reset_controller();
    if (reference_interfaces_.size() != reference_count || !bind_joint_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Incomplete arm controller interfaces");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_deactivate(const rclcpp_lifecycle::State &)
{
    reset_controller();
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_error(const rclcpp_lifecycle::State &)
{
    reset_controller();
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_shutdown(const rclcpp_lifecycle::State &)
{
    reset_controller();
    return CallbackReturn::SUCCESS;
}

void ArmMitController::reset_controller()
{
    pending_mode_.store(std::nullopt);
    disable();
    reset_reference();
}

void ArmMitController::disable()
{
    for (auto & command : command_interfaces_) {
        command.set_value(0.0);
    }
    requested_mode_ = ArmControlMode::DisableMode;
    target_ = {};
    set_active_mode(ArmControlMode::DisableMode);
}

controller_interface::InterfaceConfiguration
ArmMitController::command_interface_configuration() const
{
    return make_interface_configuration(joint_names_, command_interface_names);
}

controller_interface::InterfaceConfiguration
ArmMitController::state_interface_configuration() const
{
    return make_interface_configuration(joint_names_, state_interface_names);
}

bool ArmMitController::bind_joint_interfaces()
{
    if (command_interfaces_.size() != ArmDof * command_interface_names.size() ||
        state_interfaces_.size() != ArmDof * state_interface_names.size()) {
        return false;
    }

    const auto bind = [this](
        const std::string & joint, const auto & interfaces, const auto & names, const auto & indices)
    {
        for (std::size_t i = 0; i < names.size(); ++i) {
            const auto match = std::find_if(interfaces.begin(), interfaces.end(), [&](const auto & handle) {
                return handle.get_prefix_name() == joint && handle.get_interface_name() == names[i];
            });
            if (match == interfaces.end()) {
                RCLCPP_ERROR(get_node()->get_logger(), "Missing interface %s/%s", joint.c_str(), names[i]);
                return false;
            }
            *indices[i] = static_cast<std::size_t>(match - interfaces.begin());
        }
        return true;
    };

    for (std::size_t i = 0; i < ArmDof; ++i) {
        auto & joint = joints_[i];
        const std::array command_indices{
            &joint.position_command, &joint.velocity_command, &joint.effort_command,
            &joint.kp_command, &joint.kd_command, &joint.enable_command
        };
        const std::array state_indices{
            &joint.position_state, &joint.velocity_state, &joint.effort_state,
            &joint.feedback_age_state, &joint.error_label_state
        };
        if (!bind(joint_names_[i], command_interfaces_, command_interface_names, command_indices) ||
            !bind(joint_names_[i], state_interfaces_, state_interface_names, state_indices)) {
            return false;
        }
    }
    return true;
}

std::vector<hardware_interface::CommandInterface>
ArmMitController::on_export_reference_interfaces()
{
    // 导出后只改槽位的值，已接收的完整参考单独保存在 target_。
    reference_interfaces_.resize(reference_count, no_reference);
    const std::string controller_name = get_node()->get_name();
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(reference_count);
    for (std::size_t i = 0; i < ArmDof; ++i) {
        interfaces.emplace_back(
            controller_name, joint_names_[i] + "/position", &reference_interfaces_[i * 2]);
        interfaces.emplace_back(
            controller_name, joint_names_[i] + "/velocity", &reference_interfaces_[i * 2 + 1]);
    }
    interfaces.emplace_back(
        controller_name, "reference_sequence", &reference_interfaces_[reference_sequence_index]);
    return interfaces;
}

bool ArmMitController::on_set_chained_mode(bool)
{
    reset_reference();
    return true;
}

void ArmMitController::reset_reference()
{
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), no_reference);
    last_reference_sequence_ = -1.0;
    target_ = {};
    tracking_requested_at_ = {};
    last_reference_at_ = {};
}

ReturnType ArmMitController::update_reference_from_subscribers()
{
    return ReturnType::OK;
}

ReturnType ArmMitController::update_and_write_commands(
    const rclcpp::Time &, const rclcpp::Duration & period)
{
    // 只消费一次。超时或故障只改变本地模式，不覆盖并发到达的新请求。
    const auto request = pending_mode_.exchange(std::nullopt);
    const bool mode_changed = request && *request != requested_mode_;
    if (mode_changed) {
        requested_mode_ = *request;
        target_ = {};
    }
    if (requested_mode_ == ArmControlMode::DisableMode) {
        return write_mode(ArmControlMode::DisableMode, period.seconds());
    }

    const auto now = SteadyClock::now();
    const auto feedback = read_runtime_state();
    if (feedback == FeedbackStatus::Invalid || feedback == FeedbackStatus::Fault) {
        disable();
        RCLCPP_ERROR(get_node()->get_logger(), "Arm disabled: %s",
            feedback == FeedbackStatus::Fault ? "motor fault" : "invalid or stale feedback");
        return ReturnType::OK;
    }
    if (feedback == FeedbackStatus::EnableLost) {
        disable();
        RCLCPP_ERROR(get_node()->get_logger(), "Arm disabled: motor enable lost");
        return ReturnType::OK;
    }

    auto mode = requested_mode_;
    if (mode == ArmControlMode::TrackingMode) {
        if (reference_interfaces_.size() != reference_count) {
            disable();
            return ReturnType::ERROR;
        }
        mode = update_tracking_reference(now, mode_changed);
    }
    if (mode == ArmControlMode::DisableMode) {
        return write_mode(mode, period.seconds());
    }

    if (enable_started_at_ &&
        now - *enable_started_at_ > std::chrono::duration<double>(enable_timeout_s_)) {
        disable();
        RCLCPP_ERROR(get_node()->get_logger(), "Arm disabled: enable acknowledgement timed out");
        return ReturnType::OK;
    }
    if (!compute_gravity_compensation()) {
        disable();
        return ReturnType::ERROR;
    }

    if (feedback == FeedbackStatus::NotAllEnabled) {
        // 失能轴需要 enable 才能启动，已使能轴此时只收到零增益、零力矩。
        if (!enable_started_at_) {
            enable_started_at_ = now;
        }
        if (!write_command_frame({}, true)) {
            disable();
            return ReturnType::ERROR;
        }
        return ReturnType::OK;
    }
    enable_started_at_.reset();

    if (mode == ArmControlMode::TrackingMode && current_active_mode_ != mode) {
        // 等待使能时 Motion 可能仍在推进。首帧锁定实测值，再让 Motion 重建插值起点。
        reference_interfaces_[reference_sequence_index] = sync_reference_sequence;
        target_.position = state_.position;
        target_.velocity.fill(0.0);
    }
    return write_mode(mode, period.seconds());
}

ArmControlMode ArmMitController::update_tracking_reference(TimePoint now, bool entering)
{
    if (entering) {
        tracking_requested_at_ = now;
    }

    const double sequence = reference_interfaces_[reference_sequence_index];
    const bool valid_sequence = sequence >= 0.0 && sequence <= max_reference_sequence &&
        std::trunc(sequence) == sequence;
    const bool sequence_restarted = !entering && valid_sequence && sequence < last_reference_sequence_;
    const bool tracking = current_active_mode_ == ArmControlMode::TrackingMode;
    const auto timeout = std::chrono::duration<double>(reference_timeout_s_);
    const bool first_reference_missing = !target_.valid && now - tracking_requested_at_ > timeout;
    const bool reference_expired = target_.valid && now - last_reference_at_ > timeout;
    if (!is_in_chained_mode() || (tracking && !target_.valid) ||
        first_reference_missing || reference_expired || sequence_restarted) {
        // 尚未进入 Tracking 时保留原模式。已进入后断链、超时或序号回退则锁姿。
        requested_mode_ = tracking ? ArmControlMode::LockingMode : current_active_mode_;
        target_ = {};
        return requested_mode_;
    }

    if (entering) {
        // 请求前留下的整组数据只能作为序号基准。
        last_reference_sequence_ = valid_sequence ? sequence : -1.0;
    } else if (valid_sequence && sequence > last_reference_sequence_) {
        last_reference_sequence_ = sequence;
        const auto & limits = gravity_model_.get_joint_params();
        ArmTarget next{};
        next.valid = true;
        for (std::size_t i = 0; i < ArmDof; ++i) {
            const double position = reference_interfaces_[i * 2];
            const double velocity = reference_interfaces_[i * 2 + 1];
            if (!std::isfinite(position) || !std::isfinite(velocity) ||
                position < limits[i].lower_limit || position > limits[i].upper_limit ||
                std::abs(velocity) > limits[i].max_velocity) {
                next.valid = false;
                break;
            }
            next.position[i] = position;
            next.velocity[i] = velocity;
        }
        if (next.valid) {
            target_ = next;
            last_reference_at_ = now;
        }
    }

    // Motion 同一周期写满十二个分量，最后写序号。旧槽位不能补齐下次的残帧。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), no_reference);
    if (!target_.valid) {
        reference_interfaces_[reference_sequence_index] = sync_reference_sequence;
        return current_active_mode_;
    }
    return ArmControlMode::TrackingMode;
}

ArmMitController::FeedbackStatus ArmMitController::read_runtime_state()
{
    bool all_enabled = true;
    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto & joint = joints_[i];
        const double position = state_interfaces_[joint.position_state].get_value();
        const double velocity = state_interfaces_[joint.velocity_state].get_value();
        const double effort = state_interfaces_[joint.effort_state].get_value();
        const double feedback_age_s = state_interfaces_[joint.feedback_age_state].get_value();
        const double error_label = state_interfaces_[joint.error_label_state].get_value();

        if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(effort) ||
            !std::isfinite(feedback_age_s) || feedback_age_s < 0.0 ||
            feedback_age_s > feedback_timeout_s_ || !std::isfinite(error_label)) {
            return FeedbackStatus::Invalid;
        }
        if (error_label != feedback_disabled && error_label != feedback_enabled) {
            return FeedbackStatus::Fault;
        }
        // 等待其余轴期间，已确认的轴掉使能也必须停止整组。
        const bool enabled = error_label == feedback_enabled;
        if (!enabled && enable_acknowledged_[i]) {
            return FeedbackStatus::EnableLost;
        }
        enable_acknowledged_[i] = enabled;
        all_enabled = all_enabled && enabled;
        state_.position[i] = position;
        state_.velocity[i] = velocity;
        state_.effort[i] = effort;
    }
    return all_enabled ? FeedbackStatus::Enabled : FeedbackStatus::NotAllEnabled;
}

void ArmMitController::set_active_mode(ArmControlMode mode)
{
    if (mode == ArmControlMode::DisableMode) {
        enable_started_at_.reset();
        enable_acknowledged_.fill(false);
    }
    if (mode == current_active_mode_) {
        return;
    }

    current_active_strategy_->onExit();
    switch (mode) {
        case ArmControlMode::DisableMode:
            current_active_strategy_ = &disable_mode_;
            break;
        case ArmControlMode::GravityMode:
            current_active_strategy_ = &gravity_mode_;
            break;
        case ArmControlMode::TrackingMode:
            current_active_strategy_ = &tracking_mode_;
            break;
        case ArmControlMode::LockingMode:
            current_active_strategy_ = &locking_mode_;
            break;
    }
    current_active_mode_ = mode;
    current_active_strategy_->onEnter(state_, target_);
}

ReturnType ArmMitController::write_mode(ArmControlMode mode, double dt)
{
    set_active_mode(mode);
    ArmMitCommandFrame frame{};
    if (!current_active_strategy_->compute(state_, target_, gravity_compensation_, dt, frame) ||
        !write_command_frame(frame, mode != ArmControlMode::DisableMode)) {
        disable();
        return ReturnType::ERROR;
    }
    return ReturnType::OK;
}

bool ArmMitController::write_command_frame(const ArmMitCommandFrame & frame, bool enable)
{
    if (enable && pending_mode_.load() == ArmControlMode::DisableMode) {
        disable();
        return true;
    }

    // 先校验整组六轴，再统一写入全部命令。
    for (std::size_t i = 0; i < ArmDof; ++i) {
        if (!std::isfinite(frame.position[i]) || !std::isfinite(frame.velocity[i]) ||
            !std::isfinite(frame.effort_ff[i]) || !std::isfinite(frame.kp[i]) ||
            !std::isfinite(frame.kd[i]) || frame.kp[i] < 0.0 || frame.kd[i] < 0.0) {
            return false;
        }
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto & joint = joints_[i];
        command_interfaces_[joint.position_command].set_value(frame.position[i]);
        command_interfaces_[joint.velocity_command].set_value(frame.velocity[i]);
        command_interfaces_[joint.effort_command].set_value(frame.effort_ff[i]);
        command_interfaces_[joint.kp_command].set_value(frame.kp[i]);
        command_interfaces_[joint.kd_command].set_value(frame.kd[i]);
        command_interfaces_[joint.enable_command].set_value(enable ? 1.0 : 0.0);
    }
    return true;
}

void ArmMitController::set_arm_mode_callback(
    const std::shared_ptr<SetArmMode::Request> request,
    std::shared_ptr<SetArmMode::Response> response)
{
    ArmControlMode mode;
    switch (request->mode) {
        case SetArmMode::Request::MODE_DISABLE:
            mode = ArmControlMode::DisableMode;
            break;
        case SetArmMode::Request::MODE_GRAVITY:
            mode = ArmControlMode::GravityMode;
            break;
        case SetArmMode::Request::MODE_TRACKING:
            mode = ArmControlMode::TrackingMode;
            break;
        case SetArmMode::Request::MODE_LOCK:
            mode = ArmControlMode::LockingMode;
            break;
        default:
            response->accepted = false;
            response->message = "Unknown arm mode";
            return;
    }

    if (mode != ArmControlMode::DisableMode && pending_mode_.load() == ArmControlMode::DisableMode) {
        response->accepted = false;
        response->message = "Disable request pending";
        return;
    }
    pending_mode_.store(mode);
    response->accepted = true;
    response->message = "Mode request accepted";
}

bool ArmMitController::compute_gravity_compensation()
{
    gravity_compensation_ = ArmGravityCompensation{};

    ArmDynamicsModel::JointVector q;
    ArmDynamicsModel::JointVector gravity;

    for (std::size_t i = 0; i < ArmDof; ++i) {
        q[static_cast<Eigen::Index>(i)] = state_.position[i];
    }

    if (!gravity_model_.compute_gravity(q, gravity)) {
        return false;
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        const double torque =
            gravity_gains_[i] * gravity[index];

        if (!std::isfinite(torque)) {
            return false;
        }

        gravity_compensation_.gravity_torque[i] = torque;
    }

    gravity_compensation_.valid = true;
    return true;
}

}  // namespace engibot_arm_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_arm_controller::ArmMitController,
    controller_interface::ChainableControllerInterface)
