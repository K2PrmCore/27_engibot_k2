#include "arm_mit_controller/arm_mit_controller.hpp"
#include "arm_mit_controller/arm_reference.hpp"
#include "engibot_controller_base/mit_gains.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace engibot_controller
{
namespace
{

static_assert(
    arm_reference::joint_count == ArmModel::kDof,
    "机械臂关节数必须与动力学模型自由度一致");

}  // namespace

controller_interface::InterfaceConfiguration
ArmMitController::command_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::command_interface_names);
}

controller_interface::InterfaceConfiguration
ArmMitController::state_interface_configuration() const
{
    return mit::make_interface_configuration(joints_, mit::full_state_interface_names);
}

std::vector<std::string> ArmMitController::reference_names() const
{
    std::vector<std::string> joint_names;
    joint_names.reserve(arm_reference::joint_count);
    for (const auto & joint : joints_) {
        joint_names.push_back(joint.name);
    }
    return arm_reference::names(joint_names);
}

bool ArmMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

ArmMitController::CallbackReturn ArmMitController::declare_parameters()
{
    const auto gain_defaults = mit::load_gain_defaults("arm_mit_controller");

    auto_declare<std::vector<std::string>>("joints", {});
    declare_timeout_parameters();
    auto_declare<std::string>("enable_topic", "/robot/enable");

    auto_declare<std::vector<double>>(
        "locking_kp", gain_defaults.get_double_array("locking_kp"));
    auto_declare<std::vector<double>>(
        "locking_kd", gain_defaults.get_double_array("locking_kd"));
    auto_declare<std::vector<double>>(
        "tracking_kp", gain_defaults.get_double_array("tracking_kp"));
    auto_declare<std::vector<double>>(
        "tracking_kd", gain_defaults.get_double_array("tracking_kd"));
    auto_declare<std::vector<double>>("gravity_scale", {});
    auto_declare<std::vector<double>>(
        "gravity_kd", gain_defaults.get_double_array("gravity_kd"));

    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<std::string>("dynamics_param_path", "");
    return CallbackReturn::SUCCESS;
}

ArmMitController::CallbackReturn ArmMitController::configure_controller()
{
    const auto configured_joint_names = get_node()->get_parameter("joints").as_string_array();
    if (configured_joint_names.size() != arm_reference::joint_count) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "参数 joints 必须包含 %zu 个关节名，实际为 %zu",
            arm_reference::joint_count, configured_joint_names.size());
        return CallbackReturn::ERROR;
    }
    for (auto it = configured_joint_names.begin(); it != configured_joint_names.end(); ++it) {
        if (it->empty() || *it == "effector_joint" ||
            std::find(configured_joint_names.begin(), it, *it) != it) {
            RCLCPP_ERROR(get_node()->get_logger(), "机械臂关节无效或重复：%s", it->c_str());
            return CallbackReturn::ERROR;
        }
    }
    for (std::size_t joint_index = 0;
         joint_index < arm_reference::joint_count; ++joint_index) {
        joints_[joint_index].name = configured_joint_names[joint_index];
    }

    const auto enable_topic = get_node()->get_parameter("enable_topic").as_string();
    if (enable_topic.empty()) {
        RCLCPP_ERROR(get_node()->get_logger(), "enable_topic 无效");
        return CallbackReturn::ERROR;
    }
    if (!read_timeout_parameters()) {
        return CallbackReturn::ERROR;
    }

    auto read_six = [this](
        const std::string & parameter_name,
        const std::vector<double> & values,
        std::array<double, arm_reference::joint_count> & output,
        bool require_nonnegative) -> bool
    {
        if (values.size() != arm_reference::joint_count) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "参数 %s 必须包含 %zu 个值，实际为 %zu",
                parameter_name.c_str(), arm_reference::joint_count, values.size());
            return false;
        }
        if (!std::all_of(values.begin(), values.end(),
            [](double value) { return std::isfinite(value); })) {
            RCLCPP_ERROR(
                get_node()->get_logger(), "参数 %s 含有 NaN 或 Inf", parameter_name.c_str());
            return false;
        }
        if (require_nonnegative && !std::all_of(values.begin(), values.end(),
            [](double value) { return value >= 0.0; })) {
            RCLCPP_ERROR(
                get_node()->get_logger(), "参数 %s 必须非负", parameter_name.c_str());
            return false;
        }
        std::copy(values.begin(), values.end(), output.begin());
        return true;
    };

    mit::JointGains<arm_reference::joint_count> hold_gains{};
    mit::JointGains<arm_reference::joint_count> tracking_gains{};
    std::array<double, arm_reference::joint_count> gravity_kd{};

    const auto locking_kp = get_node()->get_parameter("locking_kp").as_double_array();
    const auto locking_kd = get_node()->get_parameter("locking_kd").as_double_array();
    const auto tracking_kp = get_node()->get_parameter("tracking_kp").as_double_array();
    const auto tracking_kd = get_node()->get_parameter("tracking_kd").as_double_array();
    const auto gravity_kd_value = get_node()->get_parameter("gravity_kd").as_double_array();
    const auto gravity_scale = get_node()->get_parameter("gravity_scale").as_double_array();

    if (!read_six("locking_kp", locking_kp, hold_gains.kp, true) ||
        !read_six("locking_kd", locking_kd, hold_gains.kd, true) ||
        !read_six("tracking_kp", tracking_kp, tracking_gains.kp, true) ||
        !read_six("tracking_kd", tracking_kd, tracking_gains.kd, true) ||
        !read_six("gravity_kd", gravity_kd_value, gravity_kd, true) ||
        !read_six("gravity_scale", gravity_scale, gravity_scale_, false)) {
        return CallbackReturn::ERROR;
    }

    std::string model_urdf_path = get_node()->get_parameter("model_urdf_path").as_string();
    std::string dynamics_param_path =
        get_node()->get_parameter("dynamics_param_path").as_string();
    try {
        if (model_urdf_path.empty()) {
            model_urdf_path = ament_index_cpp::get_package_share_directory("engibot_description")
                + "/urdf/engibot_arm_dynamic.urdf";
        }
        if (dynamics_param_path.empty()) {
            dynamics_param_path = ament_index_cpp::get_package_share_directory("arm_dynamics")
                + "/config/engibot_arm_dynamic_config.yaml";
        }
    } catch (const std::exception & exception) {
        RCLCPP_ERROR(get_node()->get_logger(), "解析功能包共享目录失败：%s", exception.what());
        return CallbackReturn::ERROR;
    }

    std::string model_error;
    if (!gravity_model_.initialize(
        model_urdf_path, dynamics_param_path, configured_joint_names, model_error)) {
        RCLCPP_ERROR(get_node()->get_logger(), "初始化重力模型失败：%s", model_error.c_str());
        return CallbackReturn::ERROR;
    }
    control_law_.configure(hold_gains, tracking_gains, gravity_kd);

    enable_receiver_.reset();
    reset_controller_state();
    disable();
    state_ = ArmState{};
    gravity_compensation_ = ArmGravityCompensation{};
    try {
        enable_receiver_.configure(
            get_node(), enable_topic, operator_command::Channel::Arm);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_node()->get_logger(), "创建使能接收器失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

ArmMitController::CallbackReturn ArmMitController::activate_controller()
{
    if (reference_interfaces_.size() != arm_reference::count || !bind_joint_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "机械臂控制器接口不完整");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void ArmMitController::reset_controller()
{
    enable_receiver_.clear();
    reset_controller_state();
    disable();
}

void ArmMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

bool ArmMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() !=
            arm_reference::joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() !=
            arm_reference::joint_count * mit::full_state_interface_names.size()) {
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

void ArmMitController::on_authorization_boundary(
    mit::TimePoint now, const Authorization & authorization)
{
    Base::on_authorization_boundary(now, authorization);
    if (authorization.new_generation) {
        tracking_blocked_ = false;
        tracking_block_epoch_ = 0;
    }
    disable();
}

ArmMitController::ReferenceDecodeResult ArmMitController::decode_reference(
    mit::TimePoint now, const Authorization & authorization,
    const Frame & frame, Reference & reference)
{
    std::uint64_t mode_index = 0;
    if (!operator_command::is_exact_nonnegative_integer(
            frame[arm_reference::execution_mode], mode_index) ||
        mode_index > arm_reference::execution_hold) {
        return ReferenceDecodeResult::Rejected;
    }
    const ArmControlState state =
        control_state_from_execution_mode(static_cast<std::uint8_t>(mode_index));
    if (state == ArmControlState::Disable) {
        // 显式释放只丢目标和使能状态，不解除故障、跟踪阻塞或授权代次锁存。
        last_selection_ = ArmControlState::Disable;
        disable();
        return ReferenceDecodeResult::Rejected;
    }

    ArmTarget next{};
    next.valid = true;
    const auto & limits = gravity_model_.get_joint_params();
    bool target_in_limits = true;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        const double position = frame[arm_reference::position(i)];
        const double velocity = frame[arm_reference::velocity(i)];
        if (!std::isfinite(position) || !std::isfinite(velocity)) {
            next.valid = false;
            break;
        }
        if (position < limits[i].lower_limit || position > limits[i].upper_limit ||
            std::abs(velocity) > limits[i].max_velocity) {
            target_in_limits = false;
        }
        next.position[i] = position;
        next.velocity[i] = velocity;
    }
    if (!next.valid || (state == ArmControlState::Tracking && !target_in_limits)) {
        return ReferenceDecodeResult::Rejected;
    }

    // 同代严格递增且完整合法的 Hold 或 Gravity 才允许解除跟踪阻塞。
    if (tracking_blocked_ &&
        (tracking_block_epoch_ == 0 || tracking_block_epoch_ == authorization.epoch) &&
        (state == ArmControlState::Hold || state == ArmControlState::Gravity)) {
        tracking_blocked_ = false;
        tracking_block_epoch_ = 0;
    }

    const bool selection_changed = state != last_selection_;
    if (state == ArmControlState::Tracking && tracking_blocked_) {
        last_selection_ = state;
        if (selection_changed) {
            clear_reference_cache();
        }
        clear_cached_target();
        if (active_state_ == ArmControlState::Disable) {
            return ReferenceDecodeResult::Deferred;
        }
        reference = Reference{};
        reference.state = ArmControlState::Hold;
        return ReferenceDecodeResult::Accepted;
    }

    if (selection_changed) {
        last_selection_ = state;
        clear_reference_cache();
    }

    if (state == ArmControlState::Tracking) {
        if (selection_changed) {
            request_received_ = true;
            tracking_requested_at_ = now;
            reference_interfaces_[arm_reference::reference_sequence] =
                arm_reference::sync_reference_sequence;
            if (active_state_ == ArmControlState::Disable) {
                return ReferenceDecodeResult::Deferred;
            }
            reference = Reference{};
            reference.state = active_state_;
            return ReferenceDecodeResult::Accepted;
        }
        if (tracking_request_expired(now)) {
            tracking_blocked_ = true;
            tracking_block_epoch_ = authorization.epoch;
            clear_cached_target();
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "机械臂跟踪参考目标缺失；保持锁姿");
            if (active_state_ == ArmControlState::Disable) {
                return ReferenceDecodeResult::Deferred;
            }
            reference = Reference{};
            reference.state = ArmControlState::Hold;
            return ReferenceDecodeResult::Accepted;
        }
        request_received_ = true;
        reference = Reference{state, next};
        return ReferenceDecodeResult::Accepted;
    }

    request_received_ = true;
    reference = Reference{state, next};
    return ReferenceDecodeResult::Accepted;
}

void ArmMitController::on_reference_cache_cleared()
{
    request_received_ = false;
    tracking_requested_at_ = {};
}

bool ArmMitController::on_reference_unavailable(
    mit::TimePoint now, const Authorization & authorization,
    ReferenceLossReason reason, Reference & reference)
{
    reference = Reference{};
    switch (reason) {
        case ReferenceLossReason::WrongEpoch:
            disable();
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "机械臂参考授权代次与当前授权不一致；已失能");
            return false;
        case ReferenceLossReason::Missing:
        case ReferenceLossReason::Expired:
        case ReferenceLossReason::InvalidHeader:
        case ReferenceLossReason::InvalidPayload:
        case ReferenceLossReason::Duplicate:
        case ReferenceLossReason::Rollback: {
            if (reason == ReferenceLossReason::Rollback && request_received_) {
                if (last_selection_ == ArmControlState::Tracking) {
                    tracking_blocked_ = true;
                    tracking_block_epoch_ = authorization.epoch;
                    clear_cached_target();
                    if (active_state_ == ArmControlState::Disable) {
                        return false;
                    }
                    reference.state = ArmControlState::Hold;
                    return true;
                }
                if (active_state_ != ArmControlState::Disable &&
                    last_selection_ == ArmControlState::Gravity) {
                    clear_cached_target();
                    reference.state = ArmControlState::Hold;
                    return true;
                }
            }
            const ArmControlState fallback =
                fallback_without_robot_frame(now, authorization.epoch);
            if (fallback == ArmControlState::Disable) {
                return false;
            }
            reference = reference_cache_.reference;
            reference.state = fallback;
            return true;
        }
    }
    return false;
}

void ArmMitController::on_reference_released(mit::TimePoint)
{
    disable();
}

bool ArmMitController::tracking_request_expired(mit::TimePoint now) const
{
    const auto timeout = std::chrono::duration<double>(reference_timeout_s_);
    if (!request_received_) {
        return false;
    }
    if (reference_cache_.reference.target.valid) {
        return now - reference_cache_.accepted_at > timeout;
    }
    return now - tracking_requested_at_ > timeout;
}

ArmControlState ArmMitController::fallback_without_robot_frame(
    mit::TimePoint now, std::uint64_t authorization_epoch)
{
    if (!request_received_ || last_selection_ == ArmControlState::Disable) {
        clear_cached_target();
        return ArmControlState::Disable;
    }

    const bool enabling = active_state_ == ArmControlState::Disable;
    if (last_selection_ == ArmControlState::Tracking) {
        if (tracking_blocked_) {
            clear_cached_target();
            return enabling ? ArmControlState::Disable : ArmControlState::Hold;
        }
        if (tracking_request_expired(now)) {
            tracking_blocked_ = true;
            tracking_block_epoch_ = authorization_epoch;
            clear_cached_target();
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "机械臂跟踪参考目标缺失；保持锁姿");
            return enabling ? ArmControlState::Disable : ArmControlState::Hold;
        }
        if (reference_cache_.reference.target.valid) {
            return ArmControlState::Tracking;
        }
        return active_state_;
    }
    const auto timeout = std::chrono::duration<double>(reference_timeout_s_);
    if (reference_cache_.reference.target.valid &&
        now - reference_cache_.accepted_at > timeout) {
        clear_cached_target();
    }
    if (last_selection_ == ArmControlState::Gravity) {
        if (reference_cache_.reference.target.valid) {
            return ArmControlState::Gravity;
        }
        clear_cached_target();
        return enabling ? ArmControlState::Disable : ArmControlState::Hold;
    }
    if (!reference_cache_.reference.target.valid && enabling) {
        return ArmControlState::Disable;
    }
    return ArmControlState::Hold;
}

bool ArmMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double dt, JointCommands & commands)
{
    commands = {};
    if (action == mit::Action::Disable) {
        clear_active_state();
        return true;
    }
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        state_.position[i] = feedback.joints[i].position;
        state_.velocity[i] = feedback.joints[i].velocity;
        state_.effort[i] = feedback.joints[i].effort;
    }
    // 等待使能也要校验重力计算，但不输出前馈，也不提前进入锁姿或跟踪。
    if (!compute_gravity_compensation()) {
        return false;
    }
    if (action == mit::Action::Hold) {
        for (auto & command : commands) {
            command.enable = true;
        }
        return true;
    }
    if (reference.state == ArmControlState::Disable) {
        clear_active_state();
        return true;
    }
    ArmTarget target = reference.target;
    if (reference.state == ArmControlState::Tracking &&
        active_state_ != ArmControlState::Tracking) {
        // 等待使能时 Motion 可能仍在推进。首帧锁定实测值，再让 Motion 重建插值起点。
        reference_interfaces_[arm_reference::reference_sequence] =
            arm_reference::sync_reference_sequence;
        target.position = state_.position;
        target.velocity.fill(0.0);
    }
    reference_cache_.reference.target = target;
    if (reference.state == ArmControlState::Hold &&
        active_state_ != ArmControlState::Hold) {
        hold_position_ = state_.position;
    }
    ArmControlInput input{};
    input.state = reference.state;
    input.target = target;
    input.gravity = gravity_compensation_;
    input.hold_position = hold_position_;
    ArmCommand frame{};
    if (!control_law_.compute(state_, input, dt, frame)) {
        return false;
    }
    active_state_ = reference.state;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        commands[i].position = frame.position[i];
        commands[i].velocity = frame.velocity[i];
        commands[i].effort = frame.effort[i];
        commands[i].kp = frame.kp[i];
        commands[i].kd = frame.kd[i];
        commands[i].enable = true;
    }
    return true;
}

void ArmMitController::on_command_error(mit::TimePoint)
{
    disable();
}

bool ArmMitController::compute_gravity_compensation()
{
    gravity_compensation_ = ArmGravityCompensation{};
    arm_model::JointVector q;
    arm_model::JointVector gravity;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        q[static_cast<Eigen::Index>(i)] = state_.position[i];
    }
    arm_model::Dynamics & dynamics = gravity_model_;
    if (!dynamics.compute_gravity(q, gravity)) {
        return false;
    }
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        const double torque = gravity_scale_[i] * gravity[index];
        if (!std::isfinite(torque)) {
            return false;
        }
        gravity_compensation_.gravity_torque[i] = torque;
    }
    gravity_compensation_.valid = true;
    return true;
}

void ArmMitController::on_motor_fault(mit::TimePoint)
{
    disable();
}

void ArmMitController::disable()
{
    clear_commands();
    clear_reference_slots();
    clear_reference_cache();
    last_selection_ = ArmControlState::Disable;
    clear_active_state();
}

void ArmMitController::clear_active_state()
{
    active_state_ = ArmControlState::Disable;
    hold_position_.fill(0.0);
}

void ArmMitController::clear_cached_target()
{
    reference_cache_.reference.target = {};
    reference_cache_.accepted_at = {};
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::ArmMitController,
    controller_interface::ChainableControllerInterface)
