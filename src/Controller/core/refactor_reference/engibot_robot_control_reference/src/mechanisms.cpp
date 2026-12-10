#include "engibot_robot_control_reference/robot_controller.hpp"

#include <algorithm>
#include <cmath>

namespace engibot_robot_control_reference
{
void RobotController::observe_wheels(double dt)
{
  wheels_observed_ = dt > 0.0;
  for (std::size_t i = 0; i < kModules; ++i) {
    const auto & wheel = joint_state_[i];
    const auto & steer = joint_state_[kModules + i];
    modules_[i] = {steer.position, wheel.velocity};
    wheels_observed_ = wheels_observed_ && wheel.healthy && steer.healthy;
  }
  if (wheels_observed_) {
    const auto body = swerve_.feedback(modules_);
    wheels_observed_ = std::isfinite(body.vx) && std::isfinite(body.vy) && std::isfinite(body.wz);
    if (wheels_observed_) integrate_odometry(odometry_, body, dt);
  }
  if (!wheels_observed_) odometry_.body = {};
}

void RobotController::update_chassis(const OperatorSample & sample, bool world_usable, double dt)
{
  const bool world_mode = sample.drive_selected && sample.drive_mode != DriveMode::Manual;
  const auto & yaw = joint_state_[kGimbal];
  const bool healthy = wheels_observed_ && yaw.healthy &&
    (!world_mode || (world_usable && branch_status_[Gimbal] == Status::ENABLE_REQUESTED));
  if (!permit(Chassis, profile_.drive_enabled, healthy)) {
    chassis_reference_.reset();
    chassis_body_reference_ = {};
    return;
  }

  BodyTwist target{};
  if (!chassis_reference_.step(profile_.drive, sample.drive_mode, sample.drive_selected,
      sample.chassis_vx, sample.chassis_vy, sample.gimbal_yaw_rate,
      yaw.position, yaw.velocity, odometry_, dt, target)) {
    fault(Chassis, Status::CONTROL_FAULT);
    chassis_body_reference_ = {};
    return;
  }
  if (sample.drive_selected) {
    const double dx = target.vx - chassis_body_reference_.vx;
    const double dy = target.vy - chassis_body_reference_.vy;
    const double change = std::hypot(dx, dy);
    const double limit = profile_.linear_acceleration * dt;
    if (change > limit) {
      target.vx = chassis_body_reference_.vx + (limit / change) * dx;
      target.vy = chassis_body_reference_.vy + (limit / change) * dy;
    }
  }
  chassis_body_reference_ = target;

  std::array<double, kModules> wheel_limits{};
  for (std::size_t i = 0; i < kModules; ++i) wheel_limits[i] = profile_.joints[i].speed;
  const auto commands = swerve_.targets(target, modules_, wheel_limits);
  for (const auto & command : commands) {
    if (!std::isfinite(command.steer_angle) || !std::isfinite(command.wheel_rate)) {
      fault(Chassis, Status::CONTROL_FAULT);
      chassis_body_reference_ = {};
      return;
    }
  }
  for (std::size_t i = 0; i < kModules; ++i) {
    const auto steer_index = i + kModules;
    const double steering_rate = profile_.steer_position_gain *
      wrap(commands[i].steer_angle - modules_[i].steer_angle);
    // Both motors use the MIT speed servo. The outer steering angle closes on
    // measured angle without sending a possibly wrapped MIT position setpoint.
    joint_command_[i] = {0.0, commands[i].wheel_rate, 0.0, 0.0, profile_.drive_kd[i], true};
    joint_command_[steer_index] = {0.0, steering_rate, 0.0, 0.0, profile_.steer_kd[i], true};
  }
}

void RobotController::update_gimbal(const OperatorSample & sample, const ImuSample & imu,
  bool world_usable, double dt)
{
  const bool world = sample.drive_selected && sample.drive_mode != DriveMode::Manual;
  const auto & state = joint_state_[kGimbal];
  const auto & config = profile_.gimbal;
  const double speed = profile_.joints[kGimbal].speed;
  const bool within_travel = config.continuous ||
    (state.position >= config.lower && state.position <= config.upper);
  if (!permit(Gimbal, profile_.gimbal_enabled,
      state.healthy && within_travel && (!world || world_usable))) {
    gimbal_latched_ = false;
    gimbal_rate_reference_ = 0.0;
    return;
  }

  const double measured = world ? imu.yaw : state.position;
  if (!gimbal_latched_ || gimbal_world_ != world) {
    gimbal_world_ = world;
    gimbal_latched_ = true;
    gimbal_yaw_reference_ = measured;
    gimbal_rate_reference_ = std::clamp(state.velocity, -speed, speed);
  }
  const double operator_rate = sample.drive_selected ?
    std::clamp(sample.gimbal_yaw_rate, -speed, speed) : 0.0;
  const double reference = gimbal_yaw_reference_ + operator_rate * dt;
  double error = (world || config.continuous) ? wrap(reference - measured) : reference - measured;
  if (!config.continuous) {
    error = std::clamp(state.position + error, config.lower, config.upper) - state.position;
  }
  gimbal_yaw_reference_ = (world || config.continuous) ? wrap(measured + error) : measured + error;
  const double body_rate = world ? imu.yaw_rate - state.velocity : 0.0;
  const double target_rate = std::clamp(operator_rate + config.position_gain * error - body_rate, -speed, speed);
  gimbal_rate_reference_ = move_toward(gimbal_rate_reference_, target_rate, config.acceleration * dt);
  if (!config.continuous) {
    gimbal_rate_reference_ = std::clamp(gimbal_rate_reference_,
      (config.lower - state.position) / dt, (config.upper - state.position) / dt);
  }
  joint_command_[kGimbal] = {0.0, gimbal_rate_reference_, 0.0, 0.0, config.velocity_gain, true};
}

void RobotController::update_arm(const OperatorSample & sample, double dt)
{
  const auto & profile = profile_.arm;
  JointVector position;
  bool healthy = true;
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & joint = joint_state_[kArm + i];
    position[i] = joint.position;
    healthy = healthy && joint.healthy && joint.position >= profile.lower[i] && joint.position <= profile.upper[i];
  }
  if (!permit(Arm, profile_.arm_enabled, healthy)) {
    arm_latched_ = false;
    return;
  }

  const auto mode = sample.arm_selected ? sample.arm_mode : Command::LOCK;
  if (!arm_latched_ || arm_mode_ != mode) {
    arm_latched_ = true;
    arm_mode_ = mode;
    arm_position_reference_ = position;
  }

  JointVector velocity = JointVector::Zero();
  JointVector gravity = JointVector::Zero();
  bool valid = false;
  try {
    valid = arm_model_.gravity(position, gravity);
    if (valid && mode == Command::TELEOP) {
      const JointVector twist = Eigen::Map<const JointVector>(sample.arm_twist.data());
      valid = arm_model_.velocity(position, twist, profile.dls_damping, velocity);
    }
  } catch (const std::exception &) {
    valid = false;
  }
  if (!valid || (mode != Command::GRAVITY &&
      (arm_position_reference_ - position).lpNorm<Eigen::Infinity>() > profile.tracking_error)) {
    fault(Arm, Status::CONTROL_FAULT);
    arm_latched_ = false;
    return;
  }
  for (std::size_t i = 0; i < 6; ++i) {
    const auto index = kArm + i;
    if (mode == Command::TELEOP) {
      const double limit = profile_.joints[index].speed;
      const double requested = std::clamp(velocity[i], -limit, limit);
      const double next = std::clamp(arm_position_reference_[i] + requested * dt,
        profile.lower[i], profile.upper[i]);
      velocity[i] = (next - arm_position_reference_[i]) / dt;
      arm_position_reference_[i] = next;
    }
    const double effort = std::clamp(profile.gravity_scale[i] * gravity[i],
      -profile.max_effort[i], profile.max_effort[i]);
    const bool gravity_only = mode == Command::GRAVITY;
    joint_command_[index] = {gravity_only ? position[i] : arm_position_reference_[i],
      velocity[i], effort, gravity_only ? 0.0 : profile.kp[i], profile.kd[i], true};
  }
}

void RobotController::update_effector(const OperatorSample & sample, double dt)
{
  const auto & config = profile_.effector;
  const auto & state = joint_state_[kEffector];
  if (!permit(Effector, profile_.effector_enabled,
      state.healthy && state.position >= config.lower && state.position <= config.upper)) {
    effector_latched_ = false;
    return;
  }
  if (!sample.arm_selected || sample.effector_direction == 0) {
    effector_latched_ = false;
    branch_status_[Effector] = Status::DISARMED;
    return;
  }

  if (!effector_latched_) {
    effector_latched_ = true;
    effector_position_reference_ = state.position;
  }
  const auto endpoint = sample.effector_direction < 0 ? config.open : config.closed;
  const double next = move_toward(effector_position_reference_, endpoint,
    profile_.joints[kEffector].speed * dt);
  joint_command_[kEffector] = {next, (next - effector_position_reference_) / dt,
    0.0, config.kp, config.kd, true};
  effector_position_reference_ = next;
}
}  // namespace engibot_robot_control_reference
