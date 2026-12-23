#include "arm_motion_controller/arm_motion_controller.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include "arm_mit_controller/arm_reference.hpp"
#include "operator_command/operator_command.hpp"

namespace engibot_arm_controller
{

namespace operator_command = engibot_controller::operator_command;

static_assert(joint_count == ArmModel::kDof, "机械臂关节数必须与动力学模型自由度一致");

controller_interface::InterfaceConfiguration
ArmMotionController::state_interface_configuration() const
{
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
        engibot_controller::UpperJointStates<joint_count>::state_names(joint_names_)};
}

ArmMotionController::CallbackReturn ArmMotionController::on_error(
    const LifecycleState & state)
{
    // 错误恢复只撤销激活并清空命令通道快照，保留已配置的命令接收器订阅。
    return on_deactivate(state);
}

ArmMotionController::CallbackReturn ArmMotionController::declare_parameters()
{
    declare_command_parameters("arm_mit_controller");
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("model_urdf_path", "");
    // 新参数名 dynamics_param_path；dynamic_param_path 为旧别名。
    auto_declare<std::string>("dynamics_param_path", "");
    auto_declare<std::string>("dynamic_param_path", "");
    auto_declare<double>("feedback_timeout_s", input_interface::default_timeout_s());
    auto_declare<std::string>("leader_topic", "/leader_joint_states");
    auto_declare<double>("leader_timeout_s", input_interface::default_timeout_s());
    auto_declare<double>("joint_follow_duration_s", 0.1);
    auto_declare<double>("joint_follow_max_velocity", 0.5);
    auto_declare<std::string>("tip_link", "link_6");
    auto_declare<double>("teleop_dls_lambda", 0.05);
    auto_declare<double>("teleop_position_gain", 3.0);
    auto_declare<double>("teleop_rotation_gain", 3.0);
    auto_declare<std::vector<double>>(
        "teleop_joint_velocity_limit", {2.0, 1.5, 2.0, 3.0, 3.0, 3.0});
    auto_declare<double>("soft_limit_margin", 0.05);
    return CallbackReturn::SUCCESS;
}

ArmMotionController::CallbackReturn ArmMotionController::configure_controller()
{
    const auto node = get_node();
    const auto configured_joints = node->get_parameter("joints").as_string_array();
    const std::string command_error = read_command_parameters(node);
    if (configured_joints.size() != joint_count) {
        throw std::invalid_argument("机械臂参数 joints 必须包含 6 个关节");
    }
    for (std::size_t i = 0; i < joint_count; ++i) {
        joint_names_[i] = configured_joints[i];
    }
    feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
    if (!std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0) {
        throw std::invalid_argument("机械臂参数 feedback_timeout_s 必须为有限正数");
    }
    if (!command_error.empty()) {
        throw std::invalid_argument(command_error);
    }

    model_urdf_path_ = node->get_parameter("model_urdf_path").as_string();
    if (model_urdf_path_.empty()) {
        model_urdf_path_ =
            ament_index_cpp::get_package_share_directory("engibot_description")
            + "/urdf/engibot_arm_dynamic.urdf";
    }

    configure_cartesian();
    configure_leader_input();
    const std::vector<std::string> joint_list(joint_names_.begin(), joint_names_.end());
    set_reference_names(ArmMotionSpec::reference_names(joint_list));
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void ArmMotionController::configure_cartesian()
{
    const auto node = get_node();
    CartesianConfig config;
    config.tip_link = node->get_parameter("tip_link").as_string();
    config.dls_lambda = node->get_parameter("teleop_dls_lambda").as_double();
    config.position_gain = node->get_parameter("teleop_position_gain").as_double();
    config.rotation_gain = node->get_parameter("teleop_rotation_gain").as_double();
    config.soft_limit_margin = node->get_parameter("soft_limit_margin").as_double();
    const auto limits = node->get_parameter("teleop_joint_velocity_limit").as_double_array();
    if (limits.size() != joint_count) {
        throw std::invalid_argument("teleop_joint_velocity_limit 必须包含六个值");
    }
    for (std::size_t i = 0; i < joint_count; ++i) {
        config.joint_velocity_limit[i] = limits[i];
    }

    const auto new_dynamics_param_path =
        node->get_parameter("dynamics_param_path").as_string();
    const auto legacy_dynamics_param_path =
        node->get_parameter("dynamic_param_path").as_string();
    std::string dynamics_param_path = !new_dynamics_param_path.empty() ?
        new_dynamics_param_path : legacy_dynamics_param_path;
    if (dynamics_param_path.empty()) {
        dynamics_param_path =
            ament_index_cpp::get_package_share_directory("arm_dynamics")
            + "/config/engibot_arm_dynamic_config.yaml";
    }

    std::string error;
    const std::vector<std::string> joint_list(joint_names_.begin(), joint_names_.end());
    if (!cartesian_motion_.configure(
            config, model_urdf_path_, dynamics_param_path, joint_list, error)) {
        throw std::invalid_argument("笛卡尔运动配置无效：" + error);
    }
}

ArmMotionController::CallbackReturn ArmMotionController::activate_controller()
{
    stop_motion();
    if (!bind_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "机械臂状态接口不完整");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void ArmMotionController::deactivate_controller()
{
    stop_motion();
}

bool ArmMotionController::bind_interfaces()
{
    return joint_states_.bind(state_interfaces_, joint_names_);
}

bool ArmMotionController::read_feedback(Feedback & feedback)
{
    return joint_states_.read(
        state_interfaces_, feedback_timeout_s_, feedback.position, feedback.velocity);
}

bool ArmMotionController::read_target(
    const CommandContext & context, Target & target)
{
    namespace ref = engibot_controller::arm_reference;
    std::uint8_t execution_mode = ref::execution_release;
    const auto mode = operator_command::resolve_arm_mode(context.snapshot);
    switch (mode) {
        case operator_command::ArmMode::JointFollow:
        case operator_command::ArmMode::Teleop:
            execution_mode = ref::execution_tracking;
            break;
        case operator_command::ArmMode::IdleGravity:
            execution_mode = ref::execution_gravity;
            break;
        case operator_command::ArmMode::IdleLock:
            execution_mode = ref::execution_hold;
            break;
        case operator_command::ArmMode::Disabled:
        case operator_command::ArmMode::Unsupported:
        default:
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "不支持的机械臂模式；无可执行参考目标");
            stop_motion();
            return false;
    }

    target = Target{};
    target.execution_mode = execution_mode;
    target.joint_follow = mode == operator_command::ArmMode::JointFollow;
    if (mode == operator_command::ArmMode::Teleop) {
        target.cartesian.valid = true;
        target.cartesian.linear_velocity = {
            context.snapshot.arm_vx, context.snapshot.arm_vy, context.snapshot.arm_vz};
        target.cartesian.angular_velocity = {
            context.snapshot.arm_wx, context.snapshot.arm_wy, context.snapshot.arm_wz};
    }
    return true;
}

bool ArmMotionController::compute_reference(
    const CommandContext & context, const Target & target, Reference & reference)
{
    namespace ref = engibot_controller::arm_reference;
    const double dt = context.dt;
    Feedback feedback{};
    if (!std::isfinite(dt) || dt <= 0.0 || !read_feedback(feedback)) {
        stop_motion();
        return false;
    }
    reference.execution_mode = target.execution_mode;
    // Hold 与 Gravity 均发实测角和零速，下层只在进入 Hold 时捕获一次锁姿。
    const auto stationary = [&]() {
        reference.frame = {};
        reference.frame.position = feedback.position;
        reference.frame.velocity.fill(0.0);
        reference.frame.valid = true;
        reference.frame.status = MotionStatus::Running;
        return true;
    };
    if (target.execution_mode != ref::execution_tracking) {
        stop_motion();
        return stationary();
    }

    if (target.joint_follow) {
        if (follow_after_ == operator_command::TimePoint{} ||
            active_epoch_ != context.epoch || context.boundary_changed) {
            stop_motion();
            active_epoch_ = context.epoch;
            follow_after_ = context.now;
        }
        if (update_joint_follow(context, feedback, reference.frame)) {
            following_ = true;
            return true;
        }
        if (following_) {
            joint_motion_.exit();
            following_ = false;
            follow_after_ = std::chrono::steady_clock::now();
        }
        reference.execution_mode = ref::execution_hold;
        return stationary();
    }
    if (follow_after_ != operator_command::TimePoint{}) {
        // 即使中间的 Manager 锁姿帧丢失，两条跟踪路径也不直接互接。
        stop_motion();
        reference.execution_mode = ref::execution_hold;
        return stationary();
    }

    const bool sync = exported_reference_sequence() == sync_reference_sequence;
    const bool entering = active_epoch_ != context.epoch;
    if (entering || sync) {
        stop_motion();
        active_epoch_ = context.epoch;
        cartesian_motion_.enter(feedback);
    }
    if (!cartesian_motion_.update(feedback, target.cartesian, dt, reference.frame) ||
        !reference.frame.valid) {
        stop_motion();
        return false;
    }
    return true;
}

void ArmMotionController::on_invalid_command()
{
    stop_motion();
}

void ArmMotionController::on_reference_rejected()
{
    stop_motion();
}

void ArmMotionController::stop_motion()
{
    if (active_epoch_ != 0) {
        cartesian_motion_.exit();
        joint_motion_.exit();
        following_ = false;
        follow_after_ = {};
        active_epoch_ = 0;
    }
}

}  // namespace engibot_arm_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_arm_controller::ArmMotionController,
    controller_interface::ControllerInterface)
