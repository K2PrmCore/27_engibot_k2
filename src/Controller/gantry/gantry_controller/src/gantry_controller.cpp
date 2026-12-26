#include "gantry_controller/gantry_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace engibot_controller
{

namespace
{

constexpr std::array<const char *, 2> kJointNames{"gantry_x_joint", "gantry_y_joint"};

double require_parameter(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & name, bool allow_zero)
{
    const double value = node->get_parameter(name).as_double();
    if (!std::isfinite(value) || value < 0.0 || (!allow_zero && value == 0.0)) {
        throw std::invalid_argument(
            "龙门参数 " + name + " 必须为有限" + (allow_zero ? "非负" : "正") + "数");
    }
    return value;
}

}  // namespace

GantryController::GantryController() = default;

GantryController::CallbackReturn GantryController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters({"gantry_x_joint", "gantry_y_joint"});
    auto_declare<double>("max_vx", 0.5);
    auto_declare<double>("max_vy", 0.5);
    auto_declare<std::vector<double>>("hold_kp", {0.0, 0.0});
    auto_declare<std::vector<double>>("hold_kd", {2.5, 2.5});
    auto_declare<std::vector<double>>("velocity_kd", {2.5, 2.5});
    auto_declare<std::vector<double>>(
        "position_limits", {-1.0e9, 1.0e9, -1.0e9, 1.0e9});
    // x 轴（3508）串级 PID，参数名与旧 2027_engibot gantry.yaml 保持一致。
    auto_declare<double>("kp_pos", 11.0);
    auto_declare<double>("kp_vel", 2.0);
    auto_declare<double>("ki_vel", 0.03);
    auto_declare<double>("max_velocity", 1.0);
    auto_declare<double>("max_effort", 3.0);
    auto_declare<double>("soft_margin", 0.02);
    auto_declare<double>("kt_nm_per_a", 0.3);
    auto_declare<double>("current_limit_a", 5.0);
    return CallbackReturn::SUCCESS;
}

GantryController::CallbackReturn GantryController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    load_joints(node, &kJointNames);
    max_vx_ = node->get_parameter("max_vx").as_double();
    max_vy_ = node->get_parameter("max_vy").as_double();
    if (!std::isfinite(max_vx_) || max_vx_ <= 0.0 ||
        !std::isfinite(max_vy_) || max_vy_ <= 0.0) {
        throw std::invalid_argument("龙门参数 max_vx/max_vy 必须为有限正数");
    }
    hold_gains_ = load_joint_gains(node, "hold_kp", "hold_kd");
    velocity_kd_ = load_double_array(node, "velocity_kd", true);
    const auto limits = load_double_array<4>(node, "position_limits", false);
    for (std::size_t i = 0; i < 2; ++i) {
        if (limits[2 * i] >= limits[2 * i + 1]) {
            throw std::invalid_argument("龙门参数 position_limits 必须满足 min < max");
        }
        position_limits_[i] = {limits[2 * i], limits[2 * i + 1]};
    }
    kp_pos_ = require_parameter(node, "kp_pos", false);
    kp_vel_ = require_parameter(node, "kp_vel", false);
    ki_vel_ = require_parameter(node, "ki_vel", true);
    max_velocity_ = require_parameter(node, "max_velocity", false);
    max_effort_ = require_parameter(node, "max_effort", false);
    soft_margin_ = require_parameter(node, "soft_margin", true);
    kt_nm_per_a_ = require_parameter(node, "kt_nm_per_a", false);
    current_limit_a_ = require_parameter(node, "current_limit_a", false);
    stop_mechanism();
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void GantryController::stop_mechanism()
{
    hold_.reset();
    velocity_target_valid_ = false;
    velocity_integral_ = 0.0;
}

bool GantryController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.gantry_mode;
    return mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeHold ||
        mode == command_constants::kModeVelocity;
}

bool GantryController::on_enter_running(
    std::uint8_t mode, const CommandSnapshot &, const Feedback & feedback, double)
{
    velocity_integral_ = 0.0;
    if (mode == command_constants::kModeHold) {
        velocity_target_valid_ = false;
        hold_.latch(feedback);
    } else {
        hold_.reset();
        for (std::size_t i = 0; i < 2; ++i) {
            velocity_target_[i] = feedback.joints[i].position;
        }
        velocity_target_valid_ = true;
    }
    return true;
}

double GantryController::x_cascade_effort(double v_ref, double velocity, double dt)
{
    // 旧 gantry_controller.cpp effort 分支：
    //   e_v = v_ref - velocity;
    //   integral_ += ki_vel * e_v * dt;  integral_ = clamp(integral_, ±max_effort);
    //   effort = clamp(kp_vel * e_v + integral_, ±max_effort);
    const double e_v = v_ref - velocity;
    velocity_integral_ += ki_vel_ * e_v * dt;
    velocity_integral_ = std::clamp(velocity_integral_, -max_effort_, max_effort_);
    double effort = std::clamp(kp_vel_ * e_v + velocity_integral_, -max_effort_, max_effort_);
    // 旧 dji_hardware 里电流限幅 current_limit_a 折算回输出轴力矩：kt * current_limit。
    const double current_limited_effort = kt_nm_per_a_ * current_limit_a_;
    effort = std::clamp(effort, -current_limited_effort, current_limited_effort);
    return effort;
}

bool GantryController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double dt, JointCommands & commands)
{
    commands = {};
    const double dt_safe = std::clamp(dt, 1e-4, 0.05);
    if (mode == command_constants::kModeHold) {
        const auto & hold_position = hold_.latch(feedback);
        // y（DM4310）：MIT 位置保持，沿用旧 mit_kp/mit_kd（17.0 / 0.8）。
        commands[1].position = hold_position[1];
        commands[1].velocity = 0.0;
        commands[1].kp = hold_gains_.kp[1];
        commands[1].kd = hold_gains_.kd[1];
        commands[1].enable = true;

        // x（M3508+C620）：旧对接模式串级 PID，位置环目标 = Hold 锁存的当前位置。
        const double position = feedback.joints[0].position;
        const double velocity = feedback.joints[0].velocity;
        if (!std::isfinite(position) || !std::isfinite(velocity) ||
            !std::isfinite(hold_position[0])) {
            return false;
        }
        const double soft_min = position_limits_[0][0];
        const double soft_max = position_limits_[0][1];
        const double target_used = std::clamp(
            hold_position[0], soft_min + soft_margin_, soft_max - soft_margin_);
        const double e_p = target_used - position;
        double v_ref = std::clamp(kp_pos_ * e_p, -max_velocity_, max_velocity_);
        const bool at_low = position <= soft_min + soft_margin_;
        const bool at_high = position >= soft_max - soft_margin_;
        if ((v_ref > 0.0 && at_high) || (v_ref < 0.0 && at_low)) {
            v_ref = 0.0;
            velocity_integral_ = 0.0;
        }
        commands[0].position = position;
        commands[0].velocity = 0.0;
        commands[0].kp = 0.0;
        commands[0].kd = 0.0;
        commands[0].effort = x_cascade_effort(v_ref, velocity, dt_safe);
        commands[0].enable = true;
        return std::isfinite(commands[0].effort) && std::isfinite(commands[1].position);
    }
    if (mode == command_constants::kModeVelocity) {
        hold_.reset();
        const double x_position = feedback.joints[0].position;
        const double x_velocity = feedback.joints[0].velocity;
        const double y_position = feedback.joints[1].position;
        if (!std::isfinite(x_position) || !std::isfinite(x_velocity) ||
            !std::isfinite(y_position)) {
            return false;
        }
        if (!velocity_target_valid_) {
            velocity_target_[0] = x_position;
            velocity_target_[1] = y_position;
            velocity_target_valid_ = true;
        }
        // 摇杆速度给定 -> 积分位置目标（旧 robot_input publishGantry 的同一做法：
        // target += rate * dt，限幅到软限位）。
        const std::array<double, 2> rate{
            std::clamp(snapshot.gantry_vx, -max_vx_, max_vx_),
            std::clamp(snapshot.gantry_vy, -max_vy_, max_vy_)};
        for (std::size_t i = 0; i < 2; ++i) {
            velocity_target_[i] = std::clamp(
                velocity_target_[i] + rate[i] * dt_safe,
                position_limits_[i][0], position_limits_[i][1]);
        }

        // y（DM4310）：MIT 追积分目标，旧 mit_kp 17.0 / mit_kd 0.8。
        const double y_soft_min = position_limits_[1][0];
        const double y_soft_max = position_limits_[1][1];
        const double y_target_used = std::clamp(
            velocity_target_[1], y_soft_min + soft_margin_, y_soft_max - soft_margin_);
        commands[1].position = y_target_used;
        commands[1].velocity = 0.0;
        commands[1].kp = hold_gains_.kp[1];
        commands[1].kd = hold_gains_.kd[1];
        commands[1].enable = true;

        // x（M3508+C620）：旧对接模式串级 PID，位置环目标 = 积分位置目标。
        const double soft_min = position_limits_[0][0];
        const double soft_max = position_limits_[0][1];
        const double target_used = std::clamp(
            velocity_target_[0], soft_min + soft_margin_, soft_max - soft_margin_);
        const double e_p = target_used - x_position;
        double v_ref = std::clamp(kp_pos_ * e_p, -max_velocity_, max_velocity_);
        const bool at_low = x_position <= soft_min + soft_margin_;
        const bool at_high = x_position >= soft_max - soft_margin_;
        if ((v_ref > 0.0 && at_high) || (v_ref < 0.0 && at_low)) {
            v_ref = 0.0;
            velocity_integral_ = 0.0;
        }
        commands[0].position = x_position;
        commands[0].velocity = 0.0;
        commands[0].kp = 0.0;
        commands[0].kd = 0.0;
        commands[0].effort = x_cascade_effort(v_ref, x_velocity, dt_safe);
        commands[0].enable = true;
        return std::isfinite(commands[0].effort) && std::isfinite(commands[1].position);
    }
    return false;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::GantryController, controller_interface::ControllerInterface)
