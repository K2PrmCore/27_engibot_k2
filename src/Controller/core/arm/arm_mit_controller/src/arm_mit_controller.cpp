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

namespace engibot_arm_controller
{
namespace
{

static_assert(joint_count == ArmModel::kDof, "机械臂关节数必须与动力学模型自由度一致");

}  // namespace

// ROS 接口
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

// 链式接口
std::vector<std::string> ArmMitController::reference_names() const
{
    namespace ref = engibot_controller::arm_reference;
    std::vector<std::string> joint_names;
    joint_names.reserve(joint_count);
    for (const auto & joint : joints_) {
        joint_names.push_back(joint.name);
    }
    return ref::names(joint_names);
}

bool ArmMitController::on_set_chained_mode(bool)
{
    clear_commands();
    clear_reference_slots();
    reset_controller();
    return true;
}

// 生命周期
ArmMitController::CallbackReturn ArmMitController::declare_parameters()
{
    const std::string gain_section = "arm_mit_controller";
    const auto gain_defaults = mit::load_gain_defaults(gain_section);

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

    // 新参数名 gravity_scale；gravity_gains 为旧别名。
    auto_declare<std::vector<double>>("gravity_scale", {});
    auto_declare<std::vector<double>>("gravity_gains", {});
    auto_declare<std::vector<double>>(
        "gravity_kd", gain_defaults.get_double_array("gravity_kd"));

    auto_declare<std::string>("model_urdf_path", "");
    // 新参数名 dynamics_param_path；gravity_model_path 为旧别名。
    auto_declare<std::string>("dynamics_param_path", "");
    auto_declare<std::string>("gravity_model_path", "");

    return CallbackReturn::SUCCESS;
}

ArmMitController::CallbackReturn ArmMitController::configure_controller()
{
    const auto configured_joint_names = get_node()->get_parameter("joints").as_string_array();

    if (configured_joint_names.size() != joint_count) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "参数 joints 必须包含 %zu 个关节名，实际为 %zu",
            joint_count, configured_joint_names.size());
        return CallbackReturn::ERROR;
    }
    for (auto it = configured_joint_names.begin(); it != configured_joint_names.end(); ++it) {
        if (it->empty() || *it == "effector_joint" ||
            std::find(configured_joint_names.begin(), it, *it) != it) {
            RCLCPP_ERROR(get_node()->get_logger(), "机械臂关节无效或重复：%s", it->c_str());
            return CallbackReturn::ERROR;
        }
    }
    for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index) {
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
        std::array<double, joint_count> & output,
        bool require_nonnegative) -> bool
    {
        if (values.size() != joint_count) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "参数 %s 必须包含 %zu 个值，实际为 %zu",
                parameter_name.c_str(), joint_count, values.size());
            return false;
        }

        if (!std::all_of(values.begin(), values.end(),
            [](double value) { return std::isfinite(value); })) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "参数 %s 含有 NaN 或 Inf",
                parameter_name.c_str());
            return false;
        }

        if (require_nonnegative && !std::all_of(values.begin(), values.end(),
            [](double value) { return value >= 0.0; })) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "参数 %s 必须非负",
                parameter_name.c_str());
            return false;
        }

        std::copy(values.begin(), values.end(), output.begin());
        return true;
    };

    JointGains hold_gains{};
    JointGains tracking_gains{};
    std::array<double, joint_count> gravity_kd{};

    const auto locking_kp = get_node()->get_parameter("locking_kp").as_double_array();
    const auto locking_kd = get_node()->get_parameter("locking_kd").as_double_array();
    const auto tracking_kp = get_node()->get_parameter("tracking_kp").as_double_array();
    const auto tracking_kd = get_node()->get_parameter("tracking_kd").as_double_array();
    const auto gravity_kd_value = get_node()->get_parameter("gravity_kd").as_double_array();
    const auto new_gravity_scale =
        get_node()->get_parameter("gravity_scale").as_double_array();
    const auto legacy_gravity_scale =
        get_node()->get_parameter("gravity_gains").as_double_array();
    const bool use_new_gravity_scale = !new_gravity_scale.empty();
    const auto & gravity_scale_values =
        use_new_gravity_scale ? new_gravity_scale : legacy_gravity_scale;
    const std::string gravity_scale_parameter =
        use_new_gravity_scale ? "gravity_scale" : "gravity_gains";

    if (!read_six("locking_kp", locking_kp, hold_gains.kp, true) ||
        !read_six("locking_kd", locking_kd, hold_gains.kd, true) ||
        !read_six("tracking_kp", tracking_kp, tracking_gains.kp, true) ||
        !read_six("tracking_kd", tracking_kd, tracking_gains.kd, true) ||
        !read_six("gravity_kd", gravity_kd_value, gravity_kd, true) ||
        !read_six(gravity_scale_parameter, gravity_scale_values, gravity_scale_, false)) {
        return CallbackReturn::ERROR;
    }

    std::string model_urdf_path =
        get_node()->get_parameter("model_urdf_path").as_string();
    const auto new_dynamics_param_path =
        get_node()->get_parameter("dynamics_param_path").as_string();
    const auto legacy_dynamics_param_path =
        get_node()->get_parameter("gravity_model_path").as_string();
    std::string dynamics_param_path = !new_dynamics_param_path.empty() ?
        new_dynamics_param_path : legacy_dynamics_param_path;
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
        model_urdf_path, dynamics_param_path, configured_joint_names, model_error))
    {
        RCLCPP_ERROR(get_node()->get_logger(), "初始化重力模型失败：%s", model_error.c_str());
        return CallbackReturn::ERROR;
    }

    control_law_.configure(hold_gains, tracking_gains, gravity_kd);

    enable_receiver_.reset();
    clear_reference_cache();
    clear_active_state();
    state_ = ArmState{};
    gravity_compensation_ = ArmGravityCompensation{};
    try {
        enable_receiver_.configure(
            get_node(), enable_topic, operator_command::Channel::Arm);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(
            get_node()->get_logger(), "创建使能接收器失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

ArmMitController::CallbackReturn ArmMitController::activate_controller()
{
    namespace ref = engibot_controller::arm_reference;
    if (reference_interfaces_.size() != ref::count || !bind_joint_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "机械臂控制器接口不完整");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void ArmMitController::reset_controller()
{
    reset_enable();
    enable_receiver_.clear();
    disable();
    clear_reference_slots();
}

void ArmMitController::cleanup_controller()
{
    enable_receiver_.reset();
}

// 参考、反馈与电机使能
bool ArmMitController::bind_joint_interfaces()
{
    mit::reset_joint_interfaces(joints_);
    if (command_interfaces_.size() != joint_count * mit::command_interface_names.size() ||
        state_interfaces_.size() != joint_count * mit::full_state_interface_names.size()) {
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
    mit::TimePoint, const Authorization & authorization)
{
    if (authorization.new_generation) {
        motor_fault_latched_ = false;
        tracking_blocked_ = false;
        disable();
        reset_sequence_watermark(authorization.epoch);
        return;
    }
    // 同一授权的临时失效/恢复边界：继续清槽并失能，但保留序号水位、
    // 电机故障锁存与跟踪阻塞，等待新授权代次或合法 Hold/Gravity 处理。
    disable();
}

bool ArmMitController::read_reference(
    mit::TimePoint now, const Authorization & authorization, Reference & reference)
{
    namespace ref = engibot_controller::arm_reference;
    if (!is_in_chained_mode() || reference_interfaces_.size() != ref::count) {
        disable();
        return false;
    }

    auto & cache = reference_cache_;
    auto & watermark = sequence_watermark_;
    const auto finish = [&](ArmControlState result_state) {
        reference = cache.reference;
        reference.state = result_state;
        return result_state != ArmControlState::Disable;
    };
    const double sequence_value = reference_interfaces_[ref::reference_sequence];
    const double epoch_value = reference_interfaces_[ref::enable_epoch];
    const double execution_mode_value = reference_interfaces_[ref::execution_mode];

    std::uint64_t sequence = 0;
    std::uint64_t epoch = 0;
    std::uint64_t execution_mode_index = 0;
    const bool valid_sequence = ref::decode_reference_sequence(sequence_value, sequence);
    const bool valid_epoch =
        operator_command::is_exact_nonnegative_integer(epoch_value, epoch);
    const bool valid_execution_mode =
        operator_command::is_exact_nonnegative_integer(
            execution_mode_value, execution_mode_index) &&
        execution_mode_index <= ref::execution_hold;

    if (valid_epoch && epoch != authorization.epoch) {
        // 错代帧清目标和使能，但不得修改本授权代次已消费的序号水位、
        // 电机故障锁存或跟踪阻塞锁存。
        disable();
        clear_reference_slots();
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "机械臂参考授权代次与当前授权不一致；已失能");
        return finish(ArmControlState::Disable);
    }

    const bool header_valid = valid_sequence && valid_epoch &&
        epoch == authorization.epoch && valid_execution_mode;
    if (!header_valid) {
        clear_reference_slots();
        return finish(fallback_without_robot_frame(now));
    }

    const bool fresh_sequence = watermark.sequence == 0 ||
        sequence > watermark.sequence;
    const bool rolled_back_sequence = watermark.sequence != 0 &&
        sequence < watermark.sequence;
    if (!fresh_sequence) {
        clear_reference_slots();
        if (rolled_back_sequence && cache.request_received &&
            !motor_fault_latched_) {
            // 旧序号帧不能改变选择、刷新目标或在无合法参考时重新使能。
            if (last_selection_ == ArmControlState::Tracking) {
                tracking_blocked_ = true;
                clear_cached_target();
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "机械臂参考序号回退；保持锁姿");
                return finish(active_state_ == ArmControlState::Disable ?
                    ArmControlState::Disable : ArmControlState::Hold);
            }
            if (active_state_ != ArmControlState::Disable &&
                last_selection_ == ArmControlState::Gravity) {
                clear_cached_target();
                return finish(ArmControlState::Hold);
            }
        }
        return finish(fallback_without_robot_frame(now));
    }

    const std::uint8_t execution_mode =
        static_cast<std::uint8_t>(execution_mode_index);
    const ArmControlState state =
        control_state_from_execution_mode(execution_mode);

    if (state == ArmControlState::Disable) {
        // 显式释放只丢目标/使能状态，不解除电机故障、跟踪阻塞或授权代次锁存。
        last_selection_ = ArmControlState::Disable;
        watermark.sequence = sequence;
        watermark.epoch = epoch;
        clear_reference_slots();
        disable();
        return finish(ArmControlState::Disable);
    }

    ArmTarget next{};
    next.valid = true;
    const auto & limits = gravity_model_.get_joint_params();
    bool target_in_limits = true;
    for (std::size_t i = 0; i < joint_count; ++i) {
        const double position = reference_interfaces_[ref::position(i)];
        const double velocity = reference_interfaces_[ref::velocity(i)];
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
    if (!next.valid ||
        (state == ArmControlState::Tracking && !target_in_limits)) {
        // 残帧或跟踪越限帧消耗序号，但不能切换选择、解除跟踪阻塞或刷新旧目标。
        watermark.sequence = sequence;
        watermark.epoch = epoch;
        clear_reference_slots();
        return finish(fallback_without_robot_frame(now));
    }

    // 同代严格递增且完整合法的 Hold/Gravity 才允许解除跟踪阻塞。
    if (tracking_blocked_ &&
        (state == ArmControlState::Hold || state == ArmControlState::Gravity)) {
        tracking_blocked_ = false;
    }

    // 先提交序号，后续残帧/故障/选择变化也不能重复使用该序号。
    watermark.sequence = sequence;
    watermark.epoch = epoch;

    const bool selection_changed = state != last_selection_;
    if (state == ArmControlState::Tracking && tracking_blocked_) {
        last_selection_ = state;
        if (selection_changed) {
            clear_reference_cache();
        }
        clear_cached_target();
        clear_reference_slots();
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "机械臂跟踪阻塞已锁存；保持锁姿");
        return finish(active_state_ == ArmControlState::Disable ?
            ArmControlState::Disable : ArmControlState::Hold);
    }

    if (motor_fault_latched_) {
        // 电机级故障只接受 /robot/enable 新非零代次边界解锁；模式变化与
        // 同代帧都不能绕过，但合法帧仍消耗序号并清目标。
        last_selection_ = state;
        clear_reference_cache();
        clear_reference_slots();
        return finish(ArmControlState::Disable);
    }

    if (selection_changed) {
        last_selection_ = state;
        clear_reference_cache();
    }

    if (state == ArmControlState::Tracking) {
        if (selection_changed) {
            cache.epoch = authorization.epoch;
            cache.tracking_requested_at = now;
            cache.request_received = true;
            clear_reference_slots();
            reference_interfaces_[ref::reference_sequence] = sync_reference_sequence;
            return finish(active_state_);
        }
        if (tracking_request_expired(now)) {
            tracking_blocked_ = true;
            clear_cached_target();
            clear_reference_slots();
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "机械臂跟踪参考目标缺失；保持锁姿");
            return finish(active_state_ == ArmControlState::Disable ?
                ArmControlState::Disable : ArmControlState::Hold);
        }
        accept_cached_target(
            authorization.epoch, ArmControlState::Tracking, next, now);
        clear_reference_slots();
        return finish(cache.reference.state);
    }

    accept_cached_target(authorization.epoch, state, next, now);
    clear_reference_slots();
    return finish(cache.reference.state);
}

bool ArmMitController::tracking_request_expired(mit::TimePoint now) const
{
    const auto timeout = std::chrono::duration<double>(reference_timeout_s_);
    if (!reference_cache_.request_received) {
        return false;
    }
    if (reference_cache_.reference.target.valid) {
        return now - reference_cache_.accepted_at > timeout;
    }
    return now - reference_cache_.tracking_requested_at > timeout;
}

ArmControlState ArmMitController::fallback_without_robot_frame(mit::TimePoint now)
{
    auto & cache = reference_cache_;
    if (motor_fault_latched_) {
        clear_cached_target();
        return ArmControlState::Disable;
    }
    if (!cache.request_received || last_selection_ == ArmControlState::Disable) {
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
            clear_cached_target();
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "机械臂跟踪参考目标缺失；保持锁姿");
            return enabling ? ArmControlState::Disable : ArmControlState::Hold;
        }
        if (cache.reference.target.valid) {
            return ArmControlState::Tracking;
        }
        return active_state_;
    }
    const auto timeout = std::chrono::duration<double>(reference_timeout_s_);
    if (cache.reference.target.valid && now - cache.accepted_at > timeout) {
        clear_cached_target();
    }
    if (last_selection_ == ArmControlState::Gravity) {
        if (cache.reference.target.valid) {
            return ArmControlState::Gravity;
        }
        clear_cached_target();
        return enabling ? ArmControlState::Disable : ArmControlState::Hold;
    }
    // 锁姿在已确认使能后继续锁住本地捕获的位姿；等待确认期间过期参考
    // 不得在首次确认后启动电机。
    if (!cache.reference.target.valid && enabling) {
        return ArmControlState::Disable;
    }
    return ArmControlState::Hold;
}

// 输出与复位
bool ArmMitController::compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback, double,
    JointCommands & commands)
{
    namespace ref = engibot_controller::arm_reference;
    commands = {};
    if (action == mit::Action::Disable) {
        clear_active_state();
        return true;
    }
    for (std::size_t i = 0; i < joint_count; ++i) {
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
        reference_interfaces_[ref::reference_sequence] = sync_reference_sequence;
        target.position = state_.position;
        target.velocity.fill(0.0);
    }
    reference_cache_.reference.target = target;
    if (reference.state == ArmControlState::Hold &&
        active_state_ != ArmControlState::Hold) {
        hold_position_ = state_.position;
    }
    ArmCommand frame{};
    if (!control_law_.compute(
            reference.state, state_, target, gravity_compensation_, hold_position_, frame)) {
        return false;
    }
    active_state_ = reference.state;
    for (std::size_t i = 0; i < joint_count; ++i) {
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
    // 命令计算或写入失败只失能并清输出，保留当前序号水位与授权状态。
    disable();
}

bool ArmMitController::write_commands(const JointCommands & commands)
{
    // 先校验整组六轴，再统一写入全部命令。
    for (const auto & command : commands) {
        if (!std::isfinite(command.position) || !std::isfinite(command.velocity) ||
            !std::isfinite(command.effort) || !std::isfinite(command.kp) ||
            !std::isfinite(command.kd) || command.kp < 0.0 || command.kd < 0.0) {
            return false;
        }
    }
    return engibot_controller::MitControllerBase<joint_count, ArmReference>::write_commands(
        commands);
}

bool ArmMitController::compute_gravity_compensation()
{
    gravity_compensation_ = ArmGravityCompensation{};

    JointVector q;
    JointVector gravity;

    for (std::size_t i = 0; i < joint_count; ++i) {
        q[static_cast<Eigen::Index>(i)] = state_.position[i];
    }

    Dynamics & dynamics = gravity_model_;
    if (!dynamics.compute_gravity(q, gravity)) {
        return false;
    }

    for (std::size_t i = 0; i < joint_count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        const double torque =
            gravity_scale_[i] * gravity[index];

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
    motor_fault_latched_ = true;
    disable();
}

void ArmMitController::disable()
{
    clear_commands();
    clear_reference_cache();
    last_selection_ = ArmControlState::Disable;
    clear_active_state();
}

void ArmMitController::clear_active_state()
{
    active_state_ = ArmControlState::Disable;
    hold_position_.fill(0.0);
}

void ArmMitController::clear_reference_cache()
{
    // 只清参考缓存与有效时间；序号水位保留在 sequence_watermark_ 中。
    reference_cache_ = ReferenceCache{};
}

void ArmMitController::clear_cached_target()
{
    reference_cache_.reference.target = {};
    reference_cache_.accepted_at = {};
}

void ArmMitController::accept_cached_target(
    std::uint64_t authorization_epoch, ArmControlState state,
    const ArmTarget & next, mit::TimePoint now)
{
    reference_cache_.epoch = authorization_epoch;
    reference_cache_.reference.state = state;
    reference_cache_.reference.target = next;
    reference_cache_.accepted_at = now;
    reference_cache_.request_received = true;
}

}  // namespace engibot_arm_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_arm_controller::ArmMitController,
    controller_interface::ChainableControllerInterface)
