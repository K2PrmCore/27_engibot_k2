#include "arm_controller/arm_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "engibot_interfaces/command_constants.hpp"
#include "engibot_interfaces/timeouts.hpp"

namespace engibot_controller
{

namespace
{

static_assert(
    arm_joint_count == ArmModel::kDof,
    "机械臂关节数必须与动力学模型自由度一致");

}  // namespace

ArmController::ArmController() = default;

ArmController::CallbackReturn ArmController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters({});
    auto_declare<std::vector<double>>("hold_kp", {300.0, 400.0, 340.0, 35.0, 20.0, 5.5});
    auto_declare<std::vector<double>>("hold_kd", {0.75, 1.5, 0.65, 0.035, 0.03, 0.5});
    auto_declare<std::vector<double>>("tracking_kp", {300.0, 400.0, 340.0, 35.0, 20.0, 5.5});
    auto_declare<std::vector<double>>("tracking_kd", {0.75, 1.5, 0.65, 0.035, 0.03, 0.5});
    auto_declare<std::vector<double>>("gravity_kd", {0.75, 1.5, 0.65, 0.035, 0.03, 0.5});
    auto_declare<std::vector<double>>("gravity_scale", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<std::string>("dynamics_param_path", "");

    auto_declare<std::string>("leader_topic", "/leader_joint_states");
    auto_declare<double>("leader_timeout_s", engibot_interfaces::default_timeout_s());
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

ArmController::CallbackReturn ArmController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    joint_names_ = load_joints(node);
    if (std::find(joint_names_.begin(), joint_names_.end(), "effector_joint") !=
        joint_names_.end()) {
        throw std::invalid_argument("机械臂关节不能包含 effector_joint");
    }

    hold_gains_ = load_joint_gains(node, "hold_kp", "hold_kd");
    tracking_gains_ = load_joint_gains(node, "tracking_kp", "tracking_kd");
    gravity_kd_ = load_double_array(node, "gravity_kd", true);
    gravity_scale_ = load_double_array(node, "gravity_scale", false);

    std::string model_urdf_path = node->get_parameter("model_urdf_path").as_string();
    std::string dynamics_param_path = node->get_parameter("dynamics_param_path").as_string();
    if (model_urdf_path.empty()) {
        model_urdf_path = ament_index_cpp::get_package_share_directory("engibot_description") +
            "/urdf/engibot_arm_dynamic.urdf";
    }
    if (dynamics_param_path.empty()) {
        dynamics_param_path = ament_index_cpp::get_package_share_directory("arm_model") +
            "/config/engibot_arm_dynamic_config.yaml";
    }
    std::string error;
    const std::vector<std::string> joint_list(joint_names_.begin(), joint_names_.end());
    if (!model_.initialize(model_urdf_path, dynamics_param_path, joint_list, error)) {
        throw std::invalid_argument("初始化机械臂模型失败：" + error);
    }

    CartesianConfig cartesian_config;
    cartesian_config.tip_link = node->get_parameter("tip_link").as_string();
    cartesian_config.dls_lambda = node->get_parameter("teleop_dls_lambda").as_double();
    cartesian_config.position_gain = node->get_parameter("teleop_position_gain").as_double();
    cartesian_config.rotation_gain = node->get_parameter("teleop_rotation_gain").as_double();
    cartesian_config.soft_limit_margin = node->get_parameter("soft_limit_margin").as_double();
    cartesian_config.joint_velocity_limit =
        load_double_array(node, "teleop_joint_velocity_limit", true);
    if (!cartesian_motion_.configure(cartesian_config, model_, error)) {
        throw std::invalid_argument("笛卡尔运动配置无效：" + error);
    }

    JointLimits limits;
    const auto & params = model_.get_joint_params();
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        limits.lower_limit[i] = params[i].lower_limit;
        limits.upper_limit[i] = params[i].upper_limit;
        limits.max_velocity[i] =
            std::min(params[i].max_velocity, cartesian_config.joint_velocity_limit[i]);
    }
    limits.max_joint_velocity = node->get_parameter("joint_follow_max_velocity").as_double();

    const auto leader_topic = node->get_parameter("leader_topic").as_string();
    leader_timeout_s_ = node->get_parameter("leader_timeout_s").as_double();
    joint_follow_duration_s_ = node->get_parameter("joint_follow_duration_s").as_double();
    if (leader_topic.empty() || !std::isfinite(leader_timeout_s_) || leader_timeout_s_ <= 0.0 ||
        !std::isfinite(joint_follow_duration_s_) || joint_follow_duration_s_ <= 0.0 ||
        !joint_motion_.configure(limits)) {
        throw std::invalid_argument("操作臂话题、时限、轨迹时长或关节限值无效");
    }

    leader_receiver_.configure(node, leader_topic, joint_names_, leader_timeout_s_);
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void ArmController::cleanup_mechanism()
{
    leader_receiver_.reset();
}

void ArmController::stop_mechanism()
{
    stop_motion();
}

void ArmController::stop_motion()
{
    cartesian_motion_.exit();
    joint_motion_.exit();
    cartesian_primed_ = false;
    following_ = false;
    follow_after_ = {};
    hold_.reset();
}

ArmJointState ArmController::to_joint_state(const Feedback & feedback)
{
    ArmJointState state;
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        state.position[i] = feedback.joints[i].position;
        state.velocity[i] = feedback.joints[i].velocity;
    }
    return state;
}

bool ArmController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.arm_mode;
    return mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeHold ||
        mode == command_constants::kModeGravity ||
        mode == command_constants::kModeTeleop ||
        mode == command_constants::kModeJointFollow;
}

bool ArmController::compute_gravity_torque(
    const Feedback & feedback, std::array<double, arm_joint_count> & torque)
{
    arm_model::JointVector q;
    arm_model::JointVector gravity;
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        q[static_cast<Eigen::Index>(i)] = feedback.joints[i].position;
    }
    arm_model::Dynamics & dynamics = model_;
    if (!dynamics.compute_gravity(q, gravity)) {
        return false;
    }
    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        const double value = gravity_scale_[i] * gravity[static_cast<Eigen::Index>(i)];
        if (!std::isfinite(value)) {
            return false;
        }
        torque[i] = value;
    }
    return true;
}

void ArmController::fill_mit_commands(
    OutputMode output_mode, const Feedback & feedback,
    const std::array<double, arm_joint_count> & gravity_torque,
    const ArmJointState & setpoint, JointCommands & commands)
{
    commands = {};
    if (output_mode == OutputMode::Hold) {
        const auto & hold_position = hold_.latch(feedback);
        for (std::size_t i = 0; i < arm_joint_count; ++i) {
            commands[i].position = hold_position[i];
            commands[i].velocity = 0.0;
            commands[i].effort = gravity_torque[i];
            commands[i].kp = hold_gains_.kp[i];
            commands[i].kd = hold_gains_.kd[i];
            commands[i].enable = true;
        }
        return;
    }

    hold_.reset();
    if (output_mode == OutputMode::Gravity) {
        for (std::size_t i = 0; i < arm_joint_count; ++i) {
            commands[i].position = feedback.joints[i].position;
            commands[i].velocity = 0.0;
            commands[i].effort = gravity_torque[i];
            commands[i].kp = 0.0;
            commands[i].kd = gravity_kd_[i];
            commands[i].enable = true;
        }
        return;
    }

    for (std::size_t i = 0; i < arm_joint_count; ++i) {
        commands[i].position = setpoint.position[i];
        commands[i].velocity = setpoint.velocity[i];
        commands[i].effort = gravity_torque[i];
        commands[i].kp = tracking_gains_.kp[i];
        commands[i].kd = tracking_gains_.kd[i];
        commands[i].enable = true;
    }
}

bool ArmController::update_joint_follow(
    const Feedback & feedback, double dt, ArmJointState & setpoint)
{
    const auto now = std::chrono::steady_clock::now();
    JointTrajectoryTarget target;
    if (!leader_receiver_.read_fresh(now, follow_after_, leader_timeout_s_, target) ||
        dt > joint_follow_duration_s_) {
        return false;
    }
    const ArmJointState state = to_joint_state(feedback);
    if (!following_) {
        joint_motion_.enter(state);
    }
    target.duration_s = joint_follow_duration_s_;
    if (!joint_motion_.update(state, target, dt, setpoint)) {
        follow_after_ = now;
        return false;
    }
    return true;
}

bool ArmController::prepare_mechanism(
    const CommandSnapshot & snapshot, std::uint8_t mode,
    const Feedback & feedback, double dt)
{
    std::array<double, arm_joint_count> gravity_torque{};
    if (!compute_gravity_torque(feedback, gravity_torque)) {
        return false;
    }
    if (mode == command_constants::kModeTeleop) {
        const ArmJointState state = to_joint_state(feedback);
        if (!cartesian_primed_) {
            cartesian_motion_.enter(state);
            cartesian_primed_ = true;
        }
        const CartesianTwist twist{
            {snapshot.arm_vx, snapshot.arm_vy, snapshot.arm_vz},
            {snapshot.arm_wx, snapshot.arm_wy, snapshot.arm_wz}};
        ArmJointState setpoint;
        if (!cartesian_motion_.update(state, twist, dt, setpoint)) {
            cartesian_motion_.exit();
            cartesian_primed_ = false;
            return false;
        }
    }
    return true;
}

bool ArmController::on_enter_running(
    std::uint8_t mode, const CommandSnapshot &, const Feedback & feedback, double)
{
    stop_motion();
    if (mode == command_constants::kModeTeleop) {
        cartesian_motion_.enter(to_joint_state(feedback));
        cartesian_primed_ = true;
    } else if (mode == command_constants::kModeJointFollow) {
        following_ = false;
        follow_after_ = std::chrono::steady_clock::now();
    }
    return true;
}

bool ArmController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double dt, JointCommands & commands)
{
    commands = {};
    std::array<double, arm_joint_count> gravity_torque{};
    if (!compute_gravity_torque(feedback, gravity_torque)) {
        return false;
    }

    ArmJointState setpoint{};
    OutputMode output_mode = OutputMode::Hold;
    if (mode == command_constants::kModeHold) {
        output_mode = OutputMode::Hold;
    } else if (mode == command_constants::kModeGravity) {
        output_mode = OutputMode::Gravity;
    } else if (mode == command_constants::kModeTeleop) {
        const ArmJointState state = to_joint_state(feedback);
        if (!cartesian_primed_) {
            cartesian_motion_.enter(state);
            cartesian_primed_ = true;
        }
        const CartesianTwist twist{
            {snapshot.arm_vx, snapshot.arm_vy, snapshot.arm_vz},
            {snapshot.arm_wx, snapshot.arm_wy, snapshot.arm_wz}};
        if (!cartesian_motion_.update(state, twist, dt, setpoint)) {
            cartesian_motion_.exit();
            cartesian_primed_ = false;
            return false;
        }
        output_mode = OutputMode::Tracking;
    } else if (mode == command_constants::kModeJointFollow) {
        if (update_joint_follow(feedback, dt, setpoint)) {
            following_ = true;
            output_mode = OutputMode::Tracking;
        } else {
            if (following_) {
                joint_motion_.exit();
                following_ = false;
                follow_after_ = std::chrono::steady_clock::now();
            }
            output_mode = OutputMode::Hold;
        }
    } else {
        return false;
    }

    fill_mit_commands(output_mode, feedback, gravity_torque, setpoint, commands);
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::ArmController, controller_interface::ControllerInterface)
