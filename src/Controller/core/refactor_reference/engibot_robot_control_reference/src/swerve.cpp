#include "engibot_robot_control_reference/swerve.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

namespace engibot_robot_control_reference
{
double wrap(double angle)
{
  return std::remainder(angle, 2.0 * kPi);
}

double move_toward(double current, double target, double max_delta)
{
  return current + std::clamp(target - current, -max_delta, max_delta);
}

void integrate_odometry(WheelOdometry & odometry, const BodyTwist & body, double dt)
{
  const double heading = odometry.yaw + 0.5 * body.wz * dt;
  odometry.x += dt * (std::cos(heading) * body.vx - std::sin(heading) * body.vy);
  odometry.y += dt * (std::sin(heading) * body.vx + std::cos(heading) * body.vy);
  odometry.yaw = wrap(odometry.yaw + body.wz * dt);
  odometry.body = body;
}

bool SwerveKinematics::configure(const std::array<Module, kModules> & modules, double radius)
{
  if (!std::isfinite(radius) || radius <= 0.0) return false;
  for (std::size_t i = 0; i < modules.size(); ++i) {
    geometry_.row(2 * i) << 1.0, 0.0, -modules[i].y;
    geometry_.row(2 * i + 1) << 0.0, 1.0, modules[i].x;
  }
  if (!geometry_.allFinite()) return false;

  const Eigen::Matrix3d normal = geometry_.transpose() * geometry_;
  const auto solver = normal.llt();
  if (solver.info() != Eigen::Success) return false;
  inverse_ = solver.solve(geometry_.transpose());
  radius_ = radius;
  return inverse_.allFinite();
}

BodyTwist SwerveKinematics::feedback(const std::array<ModuleState, kModules> & measured) const
{
  Eigen::Matrix<double, 8, 1> wheel_vectors;
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const auto & state = measured[i];
    const double speed = radius_ * state.wheel_rate;
    wheel_vectors[2 * i] = speed * std::cos(state.steer_angle);
    wheel_vectors[2 * i + 1] = speed * std::sin(state.steer_angle);
  }
  const Eigen::Vector3d body = inverse_ * wheel_vectors;
  return {body.x(), body.y(), body.z()};
}

std::array<ModuleState, kModules> SwerveKinematics::targets(const BodyTwist & body,
  const std::array<ModuleState, kModules> & measured,
  const std::array<double, kModules> & wheel_rate_limits) const
{
  const Eigen::Matrix<double, 8, 1> vectors =
    geometry_ * Eigen::Vector3d(body.vx, body.vy, body.wz);
  std::array<ModuleState, kModules> target{};
  double common_scale = 1.0;
  for (std::size_t i = 0; i < target.size(); ++i) {
    const double x = vectors[2 * i], y = vectors[2 * i + 1];
    const double magnitude = std::hypot(x, y);
    target[i].steer_angle = measured[i].steer_angle;
    if (magnitude <= 1e-9) continue;

    double error = wrap(std::atan2(y, x) - measured[i].steer_angle);
    double wheel_rate = magnitude / radius_;
    if (std::abs(error) > 0.5 * kPi) {
      error = wrap(error + kPi);
      wheel_rate = -wheel_rate;
    }
    target[i].steer_angle += error;
    target[i].wheel_rate = wheel_rate;
    common_scale = std::min(common_scale, wheel_rate_limits[i] / std::abs(wheel_rate));
  }
  for (std::size_t i = 0; i < target.size(); ++i) {
    const double error = wrap(target[i].steer_angle - measured[i].steer_angle);
    target[i].wheel_rate *= common_scale * std::max(0.0, std::cos(error));
  }
  return target;
}

bool ChassisReference::step(const DrivePolicy & policy, DriveMode mode, bool drive_selected,
  double vx_gimbal, double vy_gimbal, double gimbal_rate_command, double yaw_relative,
  double yaw_rate_relative, const WheelOdometry & odometry, double dt, BodyTwist & body)
{
  body = {};
  if (!drive_selected) {
    reset();
    return true;
  }

  const double speed = std::hypot(vx_gimbal, vy_gimbal);
  const double scale = speed > policy.linear_limit ? policy.linear_limit / speed : 1.0;
  body.vx = scale * (std::cos(yaw_relative) * vx_gimbal - std::sin(yaw_relative) * vy_gimbal);
  body.vy = scale * (std::sin(yaw_relative) * vx_gimbal + std::cos(yaw_relative) * vy_gimbal);

  if (mode == DriveMode::Follow && initialized_ && last_mode_ == DriveMode::Spin) {
    exiting_spin_ = true;
    spin_exit_elapsed_ = 0.0;
    yaw_reference_ = 0.0;
  } else if (mode == DriveMode::Follow && (!initialized_ || last_mode_ != DriveMode::Follow)) {
    yaw_reference_ = yaw_relative;
  }
  if (mode != DriveMode::Follow) exiting_spin_ = false;
  initialized_ = true;
  last_mode_ = mode;

  double yaw_rate = 0.0;
  if (mode == DriveMode::Spin) {
    yaw_rate = policy.spin_yaw_rate;
  } else if (exiting_spin_ && std::abs(wrap(yaw_relative)) > policy.spin_exit_angle) {
    spin_exit_elapsed_ += dt;
    if (spin_exit_elapsed_ > policy.spin_exit_timeout) return false;
    yaw_rate = policy.spin_yaw_rate;
  } else if (mode == DriveMode::Follow) {
    exiting_spin_ = false;
    const double error = wrap(yaw_relative - yaw_reference_);
    const double within_deadband = std::copysign(
      std::max(0.0, std::abs(error) - policy.follow_deadband), error);
    const double position_rate = std::clamp(
      policy.follow_kp * within_deadband, -policy.yaw_limit, policy.yaw_limit);
    yaw_rate = position_rate + policy.follow_rate_damping * yaw_rate_relative +
      policy.follow_feedforward * gimbal_rate_command;
  } else if (speed > 1e-9) {
    if (!heading_latched_) {
      yaw_reference_ = odometry.yaw;
      heading_latched_ = true;
    }
    yaw_rate = policy.manual_heading_kp * wrap(yaw_reference_ - odometry.yaw) -
      policy.manual_rate_damping * odometry.body.wz;
  } else {
    heading_latched_ = false;
  }

  if (mode != DriveMode::Manual) heading_latched_ = false;
  yaw_rate_reference_ = move_toward(yaw_rate_reference_,
    std::clamp(yaw_rate, -policy.yaw_limit, policy.yaw_limit), policy.yaw_acceleration * dt);
  body.wz = yaw_rate_reference_;
  return true;
}

void ChassisReference::reset()
{
  *this = {};
}
}  // namespace engibot_robot_control_reference
