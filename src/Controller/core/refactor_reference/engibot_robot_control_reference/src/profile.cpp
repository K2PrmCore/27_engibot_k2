#include "engibot_robot_control_reference/profile.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

namespace engibot_robot_control_reference
{
namespace
{
bool positive(double value) { return std::isfinite(value) && value > 0.0; }
bool nonnegative(double value) { return std::isfinite(value) && value >= 0.0; }

template<class Container>
bool read_array(const rclcpp_lifecycle::LifecycleNode & node, const char * name, Container & output)
{
  const auto values = node.get_parameter(name).as_double_array();
  if (static_cast<std::size_t>(output.size()) != values.size() ||
      !std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); })) {
    return false;
  }
  for (std::size_t i = 0; i < values.size(); ++i) output[i] = values[i];
  return true;
}
}  // namespace

void Profile::declare(rclcpp_lifecycle::LifecycleNode & node)
{
  // Humble's Controller Manager may already have declared YAML overrides.
  const auto declare_if_missing = [&node](const char * name, const auto & default_value) {
    if (!node.has_parameter(name)) {
      node.declare_parameter(name, default_value);
    }
  };
  for (const auto * name : {
      "module_x", "module_y", "joint_scale", "joint_zero", "joint_speed",
      "chassis.wheel_kd", "chassis.steer_kd", "arm.lower", "arm.upper",
      "arm.kp", "arm.kd", "arm.gravity_scale", "arm.max_effort"}) {
    declare_if_missing(name, std::vector<double>{});
  }
  for (const auto * name : {"mock", "publish_tf", "chassis.enabled", "gimbal.enabled",
      "gimbal.continuous", "arm.enabled", "arm.level_base", "effector.enabled"}) {
    declare_if_missing(name, false);
  }
  for (const auto * name : {
      "wheel_radius", "command_timeout_s", "feedback_timeout_s", "max_period_s", "publish_hz",
      "chassis.steer_position_gain", "chassis.linear_limit", "chassis.linear_acceleration",
      "chassis.yaw_limit", "chassis.yaw_acceleration", "chassis.spin_yaw_rate",
      "chassis.spin_exit_angle", "chassis.spin_exit_timeout",
      "chassis.follow_kp", "chassis.follow_rate_damping", "chassis.follow_feedforward",
      "chassis.follow_deadband", "chassis.manual_heading_kp", "chassis.manual_rate_damping",
      "gimbal.position_gain", "gimbal.velocity_gain", "gimbal.acceleration", "gimbal.lower",
      "gimbal.upper", "gimbal.imu_sign", "gimbal.imu_offset", "gimbal.imu_timeout_s",
      "arm.dls_damping", "arm.tracking_error", "effector.open", "effector.closed", "effector.lower",
      "effector.upper", "effector.kp", "effector.kd"}) {
    declare_if_missing(name, 0.0);
  }
  declare_if_missing("joints", std::vector<std::string>{});
  declare_if_missing("joint_calibrated", std::vector<bool>{});
  for (const auto * name : {"gimbal.imu_topic", "gimbal.imu_frame"}) {
    declare_if_missing(name, std::string{});
  }
}

bool Profile::load(rclcpp_lifecycle::LifecycleNode & node)
{
  const auto value = [&node](const char * name) { return node.get_parameter(name).as_double(); };
  const auto flag = [&node](const char * name) { return node.get_parameter(name).as_bool(); };
  const auto names_in = node.get_parameter("joints").as_string_array();
  if (names_in.size() != kJoints || std::set<std::string>(names_in.begin(), names_in.end()).size() != kJoints ||
      std::any_of(names_in.begin(), names_in.end(), [](const auto & s) { return s.empty() || s.find('/') != s.npos; })) {
    RCLCPP_ERROR(node.get_logger(), "Expected sixteen unique unqualified k2 joint names");
    return false;
  }
  std::copy(names_in.begin(), names_in.end(), names.begin());

  std::array<double, kModules> x{}, y{};
  if (!read_array(node, "module_x", x) || !read_array(node, "module_y", y) ||
      !positive(value("wheel_radius"))) {
    RCLCPP_ERROR(node.get_logger(), "Expected a wheel radius and four ordered module coordinates");
    return false;
  }
  for (std::size_t i = 0; i < kModules; ++i) modules[i] = {x[i], y[i]};

  radius = value("wheel_radius");
  command_timeout = value("command_timeout_s");
  feedback_timeout = value("feedback_timeout_s");
  max_period = value("max_period_s");
  const double publish_hz = value("publish_hz");
  if (!positive(command_timeout) || !positive(feedback_timeout) ||
      !positive(max_period) || !positive(publish_hz)) {
    RCLCPP_ERROR(node.get_logger(), "Expected positive command_timeout_s, feedback_timeout_s, max_period_s and publish_hz");
    return false;
  }
  publish_period = 1.0 / publish_hz;
  mock = flag("mock");
  publish_tf = flag("publish_tf");

  std::array<double, kJoints> speed{}, scale{}, zero{};
  const bool calibration_present = read_array(node, "joint_scale", scale) &&
    read_array(node, "joint_zero", zero) && read_array(node, "joint_speed", speed);
  const auto calibrated_axes = node.get_parameter("joint_calibrated").as_bool_array();
  for (std::size_t i = 0; i < joints.size(); ++i) {
    joints[i] = {scale[i], zero[i], speed[i], calibrated_axes.size() == kJoints && calibrated_axes[i]};
  }
  const auto calibrated = [&](std::size_t first, std::size_t last) {
    return calibration_present && std::all_of(joints.begin() + first, joints.begin() + last,
      [](const JointCalibration & j) { return j.verified && positive(std::abs(j.scale)) && positive(j.speed); });
  };

  const bool drive_gains = read_array(node, "chassis.wheel_kd", drive_kd) &&
    read_array(node, "chassis.steer_kd", steer_kd);
  steer_position_gain = value("chassis.steer_position_gain");
  linear_acceleration = value("chassis.linear_acceleration");
  drive = {value("chassis.linear_limit"), value("chassis.yaw_limit"), value("chassis.yaw_acceleration"),
    value("chassis.spin_yaw_rate"), value("chassis.spin_exit_angle"), value("chassis.spin_exit_timeout"),
    value("chassis.follow_kp"), value("chassis.follow_rate_damping"), value("chassis.follow_feedforward"),
    value("chassis.follow_deadband"), value("chassis.manual_heading_kp"), value("chassis.manual_rate_damping")};
  drive_enabled = flag("chassis.enabled") && calibrated(0, kArm) && drive_gains &&
    std::all_of(drive_kd.begin(), drive_kd.end(), positive) &&
    std::all_of(steer_kd.begin(), steer_kd.end(), positive) &&
    positive(steer_position_gain) && positive(linear_acceleration) && positive(drive.linear_limit) &&
    positive(drive.yaw_limit) && positive(drive.yaw_acceleration) &&
    positive(std::abs(drive.spin_yaw_rate)) && std::abs(drive.spin_yaw_rate) <= drive.yaw_limit &&
    positive(drive.spin_exit_angle) && drive.spin_exit_angle < kPi && positive(drive.spin_exit_timeout) &&
    positive(drive.follow_kp) && nonnegative(drive.follow_rate_damping) &&
    nonnegative(drive.follow_feedforward) && nonnegative(drive.follow_deadband) &&
    drive.follow_deadband < kPi && positive(drive.manual_heading_kp) &&
    nonnegative(drive.manual_rate_damping);

  gimbal = {value("gimbal.position_gain"), value("gimbal.velocity_gain"), value("gimbal.acceleration"),
    value("gimbal.lower"), value("gimbal.upper"), flag("gimbal.continuous"),
    node.get_parameter("gimbal.imu_topic").as_string(), node.get_parameter("gimbal.imu_frame").as_string(),
    value("gimbal.imu_sign"), value("gimbal.imu_offset"), value("gimbal.imu_timeout_s")};
  const bool imu_ready = !gimbal.imu_topic.empty() && !gimbal.imu_frame.empty() &&
    std::abs(gimbal.imu_sign) == 1.0 && std::isfinite(gimbal.imu_offset) && positive(gimbal.imu_timeout);
  gimbal_enabled = flag("gimbal.enabled") && calibrated(kGimbal, kArm) &&
    positive(gimbal.position_gain) && positive(gimbal.velocity_gain) && positive(gimbal.acceleration) &&
    (gimbal.continuous || (std::isfinite(gimbal.lower) && std::isfinite(gimbal.upper) &&
     gimbal.lower < gimbal.upper)) && (mock || imu_ready);
  if (flag("chassis.enabled") && !mock && !imu_ready) {
    RCLCPP_WARN(node.get_logger(), "Gimbal IMU calibration missing: chassis SPIN/FOLLOW will not arm");
  }

  const bool arm_vectors = read_array(node, "arm.lower", arm.lower) &&
    read_array(node, "arm.upper", arm.upper) && read_array(node, "arm.kp", arm.kp) &&
    read_array(node, "arm.kd", arm.kd) && read_array(node, "arm.gravity_scale", arm.gravity_scale) &&
    read_array(node, "arm.max_effort", arm.max_effort);
  arm.dls_damping = value("arm.dls_damping");
  arm.tracking_error = value("arm.tracking_error");
  arm.level_base = flag("arm.level_base");
  arm_enabled = flag("arm.enabled") && calibrated(kArm, kEffector) && arm_vectors &&
    (arm.lower.array() < arm.upper.array()).all() && (arm.kp.array() > 0.0).all() &&
    (arm.kd.array() > 0.0).all() && (arm.max_effort.array() > 0.0).all() &&
    (arm.gravity_scale.array() > 0.0).all() &&
    positive(arm.dls_damping) && positive(arm.tracking_error) && arm.level_base;

  effector = {value("effector.open"), value("effector.closed"), value("effector.lower"),
    value("effector.upper"), value("effector.kp"), value("effector.kd")};
  effector_enabled = flag("effector.enabled") && calibrated(kEffector, kJoints) &&
    std::isfinite(effector.lower) && std::isfinite(effector.upper) && effector.lower < effector.upper &&
    effector.lower <= std::min(effector.open, effector.closed) &&
    std::max(effector.open, effector.closed) <= effector.upper && effector.open != effector.closed &&
    std::isfinite(effector.open) && std::isfinite(effector.closed) && positive(effector.kp) && positive(effector.kd);

  if (flag("chassis.enabled") && !drive_enabled) RCLCPP_ERROR(node.get_logger(), "Chassis disabled: incomplete joint or chassis policy");
  if (flag("gimbal.enabled") && !gimbal_enabled) RCLCPP_ERROR(node.get_logger(), "Gimbal disabled: incomplete axis, travel or IMU policy");
  if (flag("arm.enabled") && !arm_enabled) RCLCPP_ERROR(node.get_logger(), "Arm disabled: incomplete limits, gains or level-base assumption");
  if (flag("effector.enabled") && !effector_enabled) RCLCPP_ERROR(node.get_logger(), "Effector disabled: incomplete travel/endpoints/gains");

  // The feedback estimator can run with the chassis disabled if its joint map is calibrated.
  return true;
}
}  // namespace engibot_robot_control_reference
