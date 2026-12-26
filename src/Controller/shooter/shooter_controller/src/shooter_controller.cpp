#include "shooter_controller/shooter_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace engibot_controller
{

namespace
{

constexpr double kTwoPi = 2.0 * M_PI;
constexpr std::array<const char *, 5> kJointNames{
    "shooter_pitch_joint",
    "shooter_yaw_joint",
    "shooter_fric_left_joint",
    "shooter_fric_right_joint",
    "shooter_trigger_joint"};

double require_positive(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const char * name)
{
    const double value = node->get_parameter(name).as_double();
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string("发射参数 ") + name + " 必须为有限正数");
    }
    return value;
}

double require_nonnegative(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const char * name)
{
    const double value = node->get_parameter(name).as_double();
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string("发射参数 ") + name + " 必须为有限非负数");
    }
    return value;
}

}  // namespace

ShooterController::ShooterController() = default;

ShooterController::CallbackReturn ShooterController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters(
        std::vector<std::string>(kJointNames.begin(), kJointNames.end()));

    auto_declare<double>("max_pitch_rate", 1.5);
    auto_declare<double>("max_yaw_rate", 2.0);
    auto_declare<std::vector<double>>("pitch_limits", {-0.35, 0.35});
    auto_declare<std::vector<double>>("yaw_limits", {-1.57, 1.57});
    auto_declare<std::vector<double>>("head_kp", {40.0, 25.0});
    auto_declare<std::vector<double>>("head_kd", {1.5, 1.0});
    auto_declare<std::vector<double>>("head_gravity_kd", {0.8, 0.5});
    auto_declare<double>("pitch_cos_gravity_torque", 0.0);
    auto_declare<double>("pitch_undocked_cos_gravity_torque", 0.0);

    auto_declare<double>("friction_target_speed", 480.0);
    auto_declare<double>("friction_ready_speed", 315.0);
    auto_declare<double>("friction_speed_lpf_alpha", 0.15);
    auto_declare<double>("friction_kd", 0.02);
    auto_declare<double>("friction_ki", 0.05);
    auto_declare<double>("friction_max_i_effort", 0.15);
    auto_declare<double>("friction_anti_leak_effort", 0.005);

    auto_declare<std::int64_t>("bullets_per_revolution", 6);
    auto_declare<double>("trigger_pos_kp", 18.0);
    auto_declare<double>("trigger_max_speed", 15.0);
    auto_declare<double>("trigger_deadband_rad", 0.01);
    auto_declare<double>("trigger_vel_kd", 0.8);
    auto_declare<double>("trigger_vel_ki", 1.5);
    auto_declare<double>("trigger_max_i_effort", 2.5);
    auto_declare<double>("trigger_stall_speed_threshold", 2.0);
    auto_declare<double>("trigger_stall_detect_s", 0.5);
    auto_declare<double>("trigger_unjam_speed", 8.0);
    auto_declare<double>("trigger_unjam_duration_s", 0.15);
    return CallbackReturn::SUCCESS;
}

ShooterController::CallbackReturn ShooterController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    load_joints(node, &kJointNames);

    max_pitch_rate_ = require_positive(node, "max_pitch_rate");
    max_yaw_rate_ = require_positive(node, "max_yaw_rate");
    pitch_limits_ = load_double_array<2>(node, "pitch_limits", false);
    yaw_limits_ = load_double_array<2>(node, "yaw_limits", false);
    if (pitch_limits_[0] >= pitch_limits_[1] || yaw_limits_[0] >= yaw_limits_[1]) {
        throw std::invalid_argument("发射参数 pitch_limits/yaw_limits 必须满足 min < max");
    }
    head_gains_ = load_joint_gains<2>(node, "head_kp", "head_kd");
    head_gravity_kd_ = load_double_array<2>(node, "head_gravity_kd", true);
    pitch_cos_gravity_torque_ = node->get_parameter("pitch_cos_gravity_torque").as_double();
    if (!std::isfinite(pitch_cos_gravity_torque_)) {
        throw std::invalid_argument("发射参数 pitch_cos_gravity_torque 必须为有限值");
    }
    pitch_undocked_cos_gravity_torque_ =
        node->get_parameter("pitch_undocked_cos_gravity_torque").as_double();
    if (!std::isfinite(pitch_undocked_cos_gravity_torque_)) {
        throw std::invalid_argument(
            "发射参数 pitch_undocked_cos_gravity_torque 必须为有限值");
    }

    friction_target_speed_ = require_positive(node, "friction_target_speed");
    friction_ready_speed_ = require_positive(node, "friction_ready_speed");
    if (friction_ready_speed_ > friction_target_speed_) {
        throw std::invalid_argument("friction_ready_speed 不能大于 friction_target_speed");
    }
    friction_speed_lpf_alpha_ = require_nonnegative(node, "friction_speed_lpf_alpha");
    if (friction_speed_lpf_alpha_ >= 1.0) {
        throw std::invalid_argument("friction_speed_lpf_alpha 必须在 [0, 1) 范围内");
    }
    friction_kd_ = require_nonnegative(node, "friction_kd");
    friction_ki_ = require_nonnegative(node, "friction_ki");
    friction_max_i_effort_ = require_nonnegative(node, "friction_max_i_effort");
    friction_anti_leak_effort_ = require_nonnegative(node, "friction_anti_leak_effort");

    const std::int64_t bullets_per_rev =
        node->get_parameter("bullets_per_revolution").as_int();
    if (bullets_per_rev < 1) {
        throw std::invalid_argument("bullets_per_revolution 必须为 >= 1 的整数");
    }
    step_angle_ = kTwoPi / static_cast<double>(bullets_per_rev);
    trigger_pos_kp_ = require_positive(node, "trigger_pos_kp");
    trigger_max_speed_ = require_positive(node, "trigger_max_speed");
    trigger_deadband_rad_ = require_nonnegative(node, "trigger_deadband_rad");
    trigger_vel_kd_ = require_nonnegative(node, "trigger_vel_kd");
    trigger_vel_ki_ = require_nonnegative(node, "trigger_vel_ki");
    trigger_max_i_effort_ = require_nonnegative(node, "trigger_max_i_effort");
    trigger_stall_speed_threshold_ = require_positive(node, "trigger_stall_speed_threshold");
    trigger_stall_detect_s_ = require_positive(node, "trigger_stall_detect_s");
    trigger_unjam_speed_ = require_positive(node, "trigger_unjam_speed");
    trigger_unjam_duration_s_ = require_positive(node, "trigger_unjam_duration_s");

    stop_mechanism();
    configure_command_receiver(node);
    return CallbackReturn::SUCCESS;
}

void ShooterController::reset_fire_state()
{
    fric_vel_lpf_.fill(0.0);
    fric_integral_.fill(0.0);
    fric_lpf_initialized_ = false;
    trigger_integral_ = 0.0;
    block_time_s_ = 0.0;
    unjam_elapsed_s_ = 0.0;
    unjamming_ = false;
    prev_fire_mode_ = command_constants::kFireStop;
}

void ShooterController::stop_mechanism()
{
    head_target_.fill(0.0);
    head_latched_ = false;
    trigger_origin_pos_ = 0.0;
    trigger_target_pos_ = 0.0;
    trigger_latched_ = false;
    reset_fire_state();
}

bool ShooterController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.shooter_mode;
    const bool mode_ok = mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeHold ||
        mode == command_constants::kModeVelocity ||
        mode == command_constants::kModeGravity;
    return mode_ok && snapshot.shooter_fire_mode <= command_constants::kFireBurst;
}

bool ShooterController::joint_required(std::size_t joint_index) const
{
    return joint_index == kPitch || joint_index == kYaw;
}

bool ShooterController::fire_joints_online(const Feedback & feedback) const
{
    return mit::valid_feedback(feedback.states[kFricLeft]) &&
        mit::valid_feedback(feedback.states[kFricRight]) &&
        mit::valid_feedback(feedback.states[kTrigger]);
}

bool ShooterController::on_enter_running(
    std::uint8_t mode, const CommandSnapshot &, const Feedback & feedback, double)
{
    head_target_[kPitch] = feedback.joints[kPitch].position;
    head_target_[kYaw] = feedback.joints[kYaw].position;
    head_latched_ = true;

    reset_fire_state();
    if (fire_joints_online(feedback) && mode != command_constants::kModeGravity) {
        trigger_origin_pos_ = feedback.joints[kTrigger].position;
        trigger_target_pos_ = feedback.joints[kTrigger].position;
        trigger_latched_ = true;
        fric_vel_lpf_[0] = feedback.joints[kFricLeft].velocity;
        fric_vel_lpf_[1] = feedback.joints[kFricRight].velocity;
        fric_lpf_initialized_ = true;
    } else {
        trigger_latched_ = false;
    }
    return true;
}

void ShooterController::update_head(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double dt, bool dji_online,
    JointCommands & commands)
{
    const double cos_gravity_torque = dji_online ?
        pitch_cos_gravity_torque_ : pitch_undocked_cos_gravity_torque_;
    const double pitch_gravity_effort =
        cos_gravity_torque * std::cos(feedback.joints[kPitch].position);

    if (mode == command_constants::kModeGravity) {
        // 柔顺对接期间实时同步目标角，保证切回 Hold/Velocity 时无跳变接管。
        head_target_[kPitch] = feedback.joints[kPitch].position;
        head_target_[kYaw] = feedback.joints[kYaw].position;
        head_latched_ = true;
        for (std::size_t i = 0; i < 2; ++i) {
            commands[i].position = feedback.joints[i].position;
            commands[i].velocity = 0.0;
            commands[i].effort = (i == kPitch) ? pitch_gravity_effort : 0.0;
            commands[i].kp = 0.0;
            commands[i].kd = head_gravity_kd_[i];
            commands[i].enable = true;
        }
        return;
    }

    if (!head_latched_) {
        head_target_[kPitch] = feedback.joints[kPitch].position;
        head_target_[kYaw] = feedback.joints[kYaw].position;
        head_latched_ = true;
    }

    const std::array<double, 2> max_rates{max_pitch_rate_, max_yaw_rate_};
    const std::array<std::array<double, 2>, 2> limits{pitch_limits_, yaw_limits_};
    std::array<double, 2> rates{0.0, 0.0};
    if (mode == command_constants::kModeVelocity) {
        rates[kPitch] = std::clamp(snapshot.shooter_pitch_rate, -max_rates[kPitch], max_rates[kPitch]);
        rates[kYaw] = std::clamp(snapshot.shooter_yaw_rate, -max_rates[kYaw], max_rates[kYaw]);
        for (std::size_t i = 0; i < 2; ++i) {
            const double min_lim = limits[i][0];
            const double max_lim = limits[i][1];
            double rate = rates[i];
            if (head_target_[i] < min_lim) {
                if (rate > 0.0) {
                    head_target_[i] = std::min(head_target_[i] + rate * dt, max_lim);
                } else {
                    rate = 0.0;
                }
            } else if (head_target_[i] > max_lim) {
                if (rate < 0.0) {
                    head_target_[i] = std::max(head_target_[i] + rate * dt, min_lim);
                } else {
                    rate = 0.0;
                }
            } else {
                const double next = std::clamp(head_target_[i] + rate * dt, min_lim, max_lim);
                rate = (next - head_target_[i]) / dt;
                head_target_[i] = next;
            }
            rates[i] = rate;
        }
    }

    for (std::size_t i = 0; i < 2; ++i) {
        commands[i].position = head_target_[i];
        commands[i].velocity = rates[i];
        commands[i].effort = (i == kPitch) ? pitch_gravity_effort : 0.0;
        commands[i].kp = head_gains_.kp[i];
        commands[i].kd = head_gains_.kd[i];
        commands[i].enable = true;
    }
}

bool ShooterController::update_friction_wheels(
    bool active, const Feedback & feedback, double dt, JointCommands & commands)
{
    constexpr std::array<std::size_t, 2> kFricIndices{kFricLeft, kFricRight};
    bool ready = true;
    for (std::size_t w = 0; w < 2; ++w) {
        const std::size_t idx = kFricIndices[w];
        const double pos_meas = feedback.joints[idx].position;
        const double vel_meas = feedback.joints[idx].velocity;
        if (!fric_lpf_initialized_) {
            fric_vel_lpf_[w] = vel_meas;
        } else {
            fric_vel_lpf_[w] = friction_speed_lpf_alpha_ * fric_vel_lpf_[w] +
                (1.0 - friction_speed_lpf_alpha_) * vel_meas;
        }
        ready = ready && (fric_vel_lpf_[w] >= friction_ready_speed_);

        if (!active) {
            fric_integral_[w] = 0.0;
            commands[idx].position = pos_meas;
            commands[idx].velocity = 0.0;
            commands[idx].effort = -friction_anti_leak_effort_;
            commands[idx].kp = 0.0;
            commands[idx].kd = 0.0;
            commands[idx].enable = true;
        } else {
            const double vel_err = friction_target_speed_ - fric_vel_lpf_[w];
            fric_integral_[w] = std::clamp(
                fric_integral_[w] + friction_ki_ * vel_err * dt,
                -friction_max_i_effort_, friction_max_i_effort_);
            commands[idx].position = pos_meas;
            commands[idx].velocity = friction_target_speed_;
            commands[idx].effort = fric_integral_[w];
            commands[idx].kp = 0.0;
            commands[idx].kd = friction_kd_;
            commands[idx].enable = true;
        }
    }
    fric_lpf_initialized_ = true;
    return ready;
}

void ShooterController::update_trigger(
    bool active, std::uint8_t fire_mode, bool fric_ready,
    const Feedback & feedback, double dt, JointCommands & commands)
{
    const double pos_meas = feedback.joints[kTrigger].position;
    const double vel_meas = feedback.joints[kTrigger].velocity;
    if (!trigger_latched_) {
        trigger_origin_pos_ = pos_meas;
        trigger_target_pos_ = pos_meas;
        trigger_latched_ = true;
    }

    if (!active) {
        trigger_integral_ = 0.0;
        block_time_s_ = 0.0;
        unjam_elapsed_s_ = 0.0;
        unjamming_ = false;
        prev_fire_mode_ = command_constants::kFireStop;
        const double vel_des = std::clamp(
            trigger_pos_kp_ * (trigger_target_pos_ - pos_meas),
            -trigger_max_speed_, trigger_max_speed_);
        commands[kTrigger].position = trigger_target_pos_;
        commands[kTrigger].velocity = vel_des;
        commands[kTrigger].effort = 0.0;
        commands[kTrigger].kp = 0.0;
        commands[kTrigger].kd = trigger_vel_kd_;
        commands[kTrigger].enable = true;
        return;
    }

    if (prev_fire_mode_ == command_constants::kFireStop) {
        trigger_origin_pos_ = pos_meas;
        trigger_target_pos_ = pos_meas;
    }

    if (fric_ready && !unjamming_) {
        if (fire_mode == command_constants::kFireSingle &&
            prev_fire_mode_ != command_constants::kFireSingle) {
            const double rel = pos_meas - trigger_origin_pos_;
            trigger_target_pos_ =
                trigger_origin_pos_ + (std::round(rel / step_angle_) + 1.0) * step_angle_;
        } else if (fire_mode == command_constants::kFireBurst &&
            (trigger_target_pos_ - pos_meas) < (step_angle_ / 9.0)) {
            const double rel = pos_meas - trigger_origin_pos_;
            const double next_pos =
                trigger_origin_pos_ + (std::round(rel / step_angle_) + 1.0) * step_angle_;
            if (next_pos > trigger_target_pos_) {
                trigger_target_pos_ = next_pos;
            }
        }
    }
    prev_fire_mode_ = fire_mode;

    double vel_des = 0.0;
    if (unjamming_) {
        unjam_elapsed_s_ += dt;
        if (unjam_elapsed_s_ < trigger_unjam_duration_s_) {
            vel_des = -trigger_unjam_speed_;
        } else {
            unjamming_ = false;
            unjam_elapsed_s_ = 0.0;
            block_time_s_ = 0.0;
            trigger_integral_ = 0.0;
            trigger_target_pos_ = pos_meas;
            vel_des = 0.0;
        }
    } else {
        const double pos_err = trigger_target_pos_ - pos_meas;
        vel_des = (std::abs(pos_err) <= trigger_deadband_rad_) ?
            0.0 : std::clamp(trigger_pos_kp_ * pos_err, -trigger_max_speed_, trigger_max_speed_);
        if (vel_des > trigger_stall_speed_threshold_ && vel_meas < 0.1 * vel_des) {
            block_time_s_ += dt;
            if (block_time_s_ >= trigger_stall_detect_s_) {
                unjamming_ = true;
                unjam_elapsed_s_ = 0.0;
                block_time_s_ = 0.0;
                trigger_integral_ = 0.0;
                vel_des = -trigger_unjam_speed_;
            }
        } else {
            block_time_s_ = 0.0;
        }
    }

    if (vel_des == 0.0) {
        trigger_integral_ = 0.0;
    } else {
        trigger_integral_ = std::clamp(
            trigger_integral_ + trigger_vel_ki_ * (vel_des - vel_meas) * dt,
            -trigger_max_i_effort_, trigger_max_i_effort_);
    }

    commands[kTrigger].position = trigger_target_pos_;
    commands[kTrigger].velocity = vel_des;
    commands[kTrigger].effort = trigger_integral_;
    commands[kTrigger].kp = 0.0;
    commands[kTrigger].kd = trigger_vel_kd_;
    commands[kTrigger].enable = true;
}

bool ShooterController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double dt, JointCommands & commands)
{
    commands = {};
    if (mode != command_constants::kModeHold &&
        mode != command_constants::kModeVelocity &&
        mode != command_constants::kModeGravity) {
        return false;
    }
    const bool dji_online = fire_joints_online(feedback);
    const bool fire_requested = (mode == command_constants::kModeVelocity) &&
        (snapshot.shooter_fire_mode != command_constants::kFireStop);

    update_head(mode, snapshot, feedback, dt, dji_online, commands);
    if (!dji_online || mode == command_constants::kModeGravity) {
        trigger_latched_ = false;
        reset_fire_state();
        if (fire_requested && !dji_online) {
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "发射体 DJI 电机未在线，忽略火控请求");
        }
    } else {
        const bool fric_ready = update_friction_wheels(fire_requested, feedback, dt, commands);
        update_trigger(
            fire_requested, snapshot.shooter_fire_mode, fric_ready, feedback, dt, commands);
    }

    for (const auto & cmd : commands) {
        if (!std::isfinite(cmd.position) || !std::isfinite(cmd.velocity) ||
            !std::isfinite(cmd.effort) || !std::isfinite(cmd.kp) || !std::isfinite(cmd.kd)) {
            return false;
        }
    }
    return true;
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::ShooterController, controller_interface::ControllerInterface)
