#include "engibot_robot_control_reference/robot_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace engibot_robot_control_reference
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;
namespace
{
std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return 0;
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

bool fresh_stamp(const rclcpp::Time & now, std::int64_t stamp, double timeout)
{
  return stamp > 0 && now.nanoseconds() >= stamp &&
    static_cast<double>(now.nanoseconds() - stamp) * 1e-9 <= timeout;
}

template<class Handle>
std::size_t index_for(const std::vector<Handle> & handles, const std::string & name)
{
  const auto handle = std::find_if(handles.begin(), handles.end(),
    [&](const auto & current) { return current.get_name() == name; });
  if (handle == handles.end()) throw std::runtime_error("Missing loaned handle " + name);
  return static_cast<std::size_t>(handle - handles.begin());
}
}  // namespace

CallbackReturn RobotController::on_init()
{
  Profile::declare(*get_node());
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  if (!profile_.load(*node) || !swerve_.configure(profile_.modules, profile_.radius)) {
    return CallbackReturn::ERROR;
  }
  if (profile_.arm_enabled) {
    const auto share = ament_index_cpp::get_package_share_directory("engibot_robot_description_reference");
    std::array<std::string, 6> arm_names;
    std::copy_n(profile_.names.begin() + kArm, arm_names.size(), arm_names.begin());
    std::string error;
    if (!arm_model_.configure(share + "/urdf/arm_dynamics.urdf",
        share + "/config/arm_inertias.yaml", arm_names, error) ||
        !arm_model_.includes_bounds(profile_.arm.lower, profile_.arm.upper)) {
      RCLCPP_ERROR(node->get_logger(), "Arm disabled: invalid model or bounds. %s", error.c_str());
      profile_.arm_enabled = false;
    }
  }

  operator_subscription_ = node->create_subscription<Command>(
    "/engibot_reference/operator", rclcpp::QoS(1).reliable(),
    [this](const Command & msg) { receive_operator(msg); });
  imu_subscription_.reset();
  if (!profile_.mock && !profile_.gimbal.imu_topic.empty()) {
    imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
      profile_.gimbal.imu_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::Imu & msg) { receive_imu(msg); });
  }

  const auto feedback_qos = rclcpp::SensorDataQoS().keep_last(1);
  odom_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
    node->create_publisher<nav_msgs::msg::Odometry>("/engibot_reference/odom", feedback_qos));
  odom_publisher_->msg_.header.frame_id = "odom";
  odom_publisher_->msg_.child_frame_id = "dummy_link";
  // No calibrated covariance model yet. Leave all dimensions conspicuously uncertain.
  for (std::size_t i = 0; i < 6; ++i) {
    odom_publisher_->msg_.pose.covariance[7 * i] = 1000.0;
    odom_publisher_->msg_.twist.covariance[7 * i] = 1000.0;
  }
  tf_publisher_.reset();
  if (profile_.publish_tf) {
    tf_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
      node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(10)));
    tf_publisher_->msg_.transforms.resize(1);
    tf_publisher_->msg_.transforms[0].header.frame_id = "odom";
    tf_publisher_->msg_.transforms[0].child_frame_id = "dummy_link";
  }
  body_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>(
    node->create_publisher<geometry_msgs::msg::TwistStamped>("/engibot_reference/chassis/body_reference", feedback_qos));
  body_publisher_->msg_.header.frame_id = "dummy_link";
  status_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Status>>(
    node->create_publisher<Status>("/engibot_reference/control_status", feedback_qos));
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration RobotController::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : profile_.names) {
    for (const auto * field : kCommandFields) config.names.emplace_back(joint + "/" + field);
  }
  return config;
}

InterfaceConfiguration RobotController::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : profile_.names) {
    for (const auto * field : kStateFields) config.names.emplace_back(joint + "/" + field);
  }
  return config;
}

CallbackReturn RobotController::on_activate(const rclcpp_lifecycle::State &)
{
  interfaces_bound_ = false;
  try {
    for (std::size_t i = 0; i < kJoints; ++i) {
      const auto & joint = profile_.names[i];
      for (std::size_t j = 0; j < kCommandFields.size(); ++j) {
        cmd_index_[i][j] = index_for(command_interfaces_, joint + "/" + kCommandFields[j]);
      }
      for (std::size_t j = 0; j < kStateFields.size(); ++j) {
        state_index_[i][j] = index_for(state_interfaces_, joint + "/" + kStateFields[j]);
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return CallbackReturn::ERROR;
  }
  interfaces_bound_ = true;
  activated_at_ = Clock::now();
  release_observed_ = false;
  armed_epoch_ = 0;
  fault_epoch_.fill(0);
  odometry_ = {};
  publish_elapsed_ = 0.0;
  reset_motion();
  joint_command_.fill({});
  write_joints();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotController::on_deactivate(const rclcpp_lifecycle::State &)
{
  release_observed_ = false;
  armed_epoch_ = 0;
  joint_command_.fill({});
  if (interfaces_bound_ && command_interfaces_.size() == kJoints * kCommandFields.size()) {
    write_joints();
  }
  interfaces_bound_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotController::on_error(const rclcpp_lifecycle::State & state)
{
  return on_deactivate(state);
}

void RobotController::receive_operator(const Command & msg)
{
  OperatorSample sample{};
  sample.received = Clock::now();
  sample.stamp_ns = stamp_ns(msg.chassis.header.stamp);
  sample.epoch = msg.arming_epoch;
  sample.authorized = msg.authorized;
  sample.released = msg.released;
  sample.drive_selected = msg.drive_selected;
  sample.arm_selected = msg.arm_selected;
  sample.drive_mode = static_cast<DriveMode>(msg.chassis_mode);
  sample.arm_mode = msg.arm_mode;
  sample.effector_direction = msg.effector_direction;
  sample.chassis_vx = msg.chassis.twist.linear.x;
  sample.chassis_vy = msg.chassis.twist.linear.y;
  sample.gimbal_yaw_rate = msg.gimbal_yaw_rate;
  const auto & arm = msg.arm.twist;
  sample.arm_twist = {arm.linear.x, arm.linear.y, arm.linear.z,
    arm.angular.x, arm.angular.y, arm.angular.z};
  sample.valid = msg.chassis.header.frame_id == "gimbal_yaw_link" && msg.arm.header.frame_id == "base_link" &&
    sample.stamp_ns > 0 && sample.stamp_ns == stamp_ns(msg.arm.header.stamp) &&
    msg.chassis_mode <= Command::SPIN && msg.arm_mode <= Command::TELEOP &&
    sample.effector_direction >= -1 && sample.effector_direction <= 1 &&
    (!msg.authorized || (msg.arming_epoch != 0 && !msg.released &&
      (msg.drive_selected != msg.arm_selected))) &&
    std::isfinite(sample.chassis_vx) && std::isfinite(sample.chassis_vy) &&
    std::isfinite(sample.gimbal_yaw_rate) &&
    std::all_of(sample.arm_twist.begin(), sample.arm_twist.end(), [](double x) { return std::isfinite(x); });
  operator_buffer_.writeFromNonRT(sample);
}

void RobotController::receive_imu(const sensor_msgs::msg::Imu & msg)
{
  ImuSample sample{};
  sample.received = Clock::now();
  sample.stamp_ns = stamp_ns(msg.header.stamp);
  const auto & q = msg.orientation;
  const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  sample.valid = msg.header.frame_id == profile_.gimbal.imu_frame && sample.stamp_ns > 0 &&
    msg.orientation_covariance[0] != -1.0 && std::isfinite(norm_sq) && norm_sq > 1e-9 &&
    std::isfinite(msg.angular_velocity.z) && std::abs(profile_.gimbal.imu_sign) == 1.0;
  if (sample.valid) {
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), norm_sq - 2.0 * (q.y*q.y + q.z*q.z));
    sample.yaw = wrap(profile_.gimbal.imu_sign * yaw + profile_.gimbal.imu_offset);
    sample.yaw_rate = profile_.gimbal.imu_sign * msg.angular_velocity.z;
  }
  imu_buffer_.writeFromNonRT(sample);
}

void RobotController::update_authority(const OperatorSample & sample, bool fresh)
{
  if (!fresh || (!sample.authorized && !sample.released)) {
    release_observed_ = false;
    armed_epoch_ = 0;
  } else if (sample.released && !sample.authorized) {
    release_observed_ = true;
    armed_epoch_ = 0;
  } else if (sample.authorized && armed_epoch_ != sample.epoch) {
    armed_epoch_ = release_observed_ ? sample.epoch : 0;
    release_observed_ = false;
  }
}

bool RobotController::permit(Branch branch, bool configured, bool healthy)
{
  if (!configured) {
    branch_status_[branch] = Status::UNCONFIGURED;
  } else if (armed_epoch_ == 0) {
    branch_status_[branch] = Status::DISARMED;
  } else if (fault_epoch_[branch] == armed_epoch_) {
    branch_status_[branch] = fault_reason_[branch];
  } else if (!healthy) {
    fault(branch, Status::FEEDBACK_FAULT);
  } else {
    branch_status_[branch] = Status::ENABLE_REQUESTED;
    return true;
  }
  return false;
}

void RobotController::fault(Branch branch, std::uint8_t reason)
{
  fault_epoch_[branch] = armed_epoch_;
  fault_reason_[branch] = reason;
  branch_status_[branch] = reason;
}

void RobotController::reset_motion()
{
  chassis_reference_.reset();
  chassis_body_reference_ = {};
  gimbal_latched_ = arm_latched_ = effector_latched_ = false;
  gimbal_rate_reference_ = 0.0;
}

void RobotController::read_joints()
{
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto & index = state_index_[i];
    const auto & calibration = profile_.joints[i];
    const double position = state_interfaces_[index[0]].get_value() * calibration.scale + calibration.zero;
    const double velocity = state_interfaces_[index[1]].get_value() * calibration.scale;
    const double raw_effort = state_interfaces_[index[2]].get_value();
    const double age = state_interfaces_[index[3]].get_value();
    const double error = state_interfaces_[index[4]].get_value();
    const double effort = calibration.scale == 0.0 ? 0.0 : raw_effort / calibration.scale;
    joint_state_[i] = {position, velocity, effort,
      calibration.verified && calibration.scale != 0.0 && calibration.speed > 0.0 &&
      std::isfinite(position) && std::isfinite(velocity) && std::isfinite(effort) &&
      std::isfinite(age) && age >= 0.0 && age <= profile_.feedback_timeout &&
      (error == 0.0 || error == 1.0)};
  }
}

void RobotController::write_joints()
{
  std::array<std::array<double, kCommandFields.size()>, kJoints> values{};
  const auto branch_for = [](std::size_t i) {
    if (i < kGimbal) return Chassis;
    if (i == kGimbal) return Gimbal;
    return i < kEffector ? Arm : Effector;
  };
  std::array<bool, 4> bad_output{};
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto & command = joint_command_[i];
    const auto & calibration = profile_.joints[i];
    if (!command.enable) continue;
    const double scale_sq = calibration.scale * calibration.scale;
    auto & raw = values[i];
    // A velocity servo has no position spring, so avoid a meaningless raw position.
    const double raw_position = command.kp > 0.0 ?
      (command.position - calibration.zero) / calibration.scale : 0.0;
    raw = {raw_position,
      std::clamp(command.velocity, -calibration.speed, calibration.speed) / calibration.scale,
      command.effort * calibration.scale, command.kp * scale_sq, command.kd * scale_sq, 1.0};
    if (!calibration.verified || calibration.scale == 0.0 || command.kp < 0.0 ||
        command.kd < 0.0 || !std::all_of(raw.begin(), raw.end(), [](double x) { return std::isfinite(x); })) {
      bad_output[branch_for(i)] = true;
    }
  }
  if (bad_output[Gimbal] && operator_drive_world_) bad_output[Chassis] = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto branch = branch_for(i);
    if (bad_output[branch]) {
      fault(branch, Status::CONTROL_FAULT);
      if (branch == Chassis) chassis_body_reference_ = {};
      values[i].fill(0.0);
    }
    for (std::size_t j = 0; j < values[i].size(); ++j) {
      command_interfaces_[cmd_index_[i][j]].set_value(values[i][j]);
    }
  }
}

return_type RobotController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!interfaces_bound_) return return_type::ERROR;
  const double dt = period.seconds();
  const auto now = Clock::now();
  const auto input = *operator_buffer_.readFromRT();
  const bool timely = std::isfinite(dt) && dt > 0.0 && dt <= profile_.max_period;
  const bool fresh = timely && input.valid && input.received >= activated_at_ && now >= input.received &&
    std::chrono::duration<double>(now - input.received).count() <= profile_.command_timeout &&
    fresh_stamp(time, input.stamp_ns, profile_.command_timeout);
  update_authority(input, fresh);
  read_joints();
  observe_wheels(timely ? dt : 0.0);

  ImuSample imu = *imu_buffer_.readFromRT();
  bool world_usable = imu.valid && imu.received >= activated_at_ && now >= imu.received &&
    std::chrono::duration<double>(now - imu.received).count() <= profile_.gimbal.imu_timeout &&
    fresh_stamp(time, imu.stamp_ns, profile_.gimbal.imu_timeout);
  if (profile_.mock) {
    world_usable = wheels_observed_ && joint_state_[kGimbal].healthy;
    imu.yaw = wrap(odometry_.yaw + joint_state_[kGimbal].position);
    imu.yaw_rate = odometry_.body.wz + joint_state_[kGimbal].velocity;
  }

  joint_command_.fill({});
  if (armed_epoch_ == 0) reset_motion();
  const double safe_dt = timely ? dt : 0.0;
  operator_drive_world_ = armed_epoch_ != 0 && input.drive_selected && input.drive_mode != DriveMode::Manual;
  update_gimbal(input, imu, world_usable, safe_dt);
  update_chassis(input, world_usable, safe_dt);
  update_arm(input, safe_dt);
  update_effector(input, safe_dt);
  write_joints();
  publish(time, input, world_usable, safe_dt);
  return return_type::OK;
}

void RobotController::publish(const rclcpp::Time & time, const OperatorSample & input,
  bool world_usable, double dt)
{
  publish_elapsed_ += dt;
  if (publish_elapsed_ < profile_.publish_period) return;
  publish_elapsed_ = 0.0;
  const double half_yaw = 0.5 * odometry_.yaw;
  const double z = std::sin(half_yaw), w = std::cos(half_yaw);
  if (wheels_observed_ && odom_publisher_->trylock()) {
    auto & msg = odom_publisher_->msg_;
    msg.header.stamp = time;
    msg.pose.pose.position.x = odometry_.x;
    msg.pose.pose.position.y = odometry_.y;
    msg.pose.pose.orientation.z = z;
    msg.pose.pose.orientation.w = w;
    msg.twist.twist.linear.x = odometry_.body.vx;
    msg.twist.twist.linear.y = odometry_.body.vy;
    msg.twist.twist.angular.z = odometry_.body.wz;
    odom_publisher_->unlockAndPublish();
  }
  if (wheels_observed_ && tf_publisher_ && tf_publisher_->trylock()) {
    auto & transform = tf_publisher_->msg_.transforms[0];
    transform.header.stamp = time;
    transform.transform.translation.x = odometry_.x;
    transform.transform.translation.y = odometry_.y;
    transform.transform.rotation.z = z;
    transform.transform.rotation.w = w;
    tf_publisher_->unlockAndPublish();
  }
  if (body_publisher_->trylock()) {
    auto & msg = body_publisher_->msg_;
    msg.header.stamp = branch_status_[Chassis] == Status::ENABLE_REQUESTED ?
      static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(input.stamp_ns, time.get_clock_type())) :
      static_cast<builtin_interfaces::msg::Time>(time);
    msg.twist.linear.x = chassis_body_reference_.vx;
    msg.twist.linear.y = chassis_body_reference_.vy;
    msg.twist.angular.z = chassis_body_reference_.wz;
    body_publisher_->unlockAndPublish();
  }
  if (status_publisher_->trylock()) {
    auto & msg = status_publisher_->msg_;
    msg.header.stamp = time;
    msg.arming_epoch = armed_epoch_;
    msg.chassis = branch_status_[Chassis];
    msg.gimbal = branch_status_[Gimbal];
    msg.arm = branch_status_[Arm];
    msg.effector = branch_status_[Effector];
    msg.wheels_observed = wheels_observed_;
    msg.imu_observed = world_usable && !profile_.mock;
    status_publisher_->unlockAndPublish();
  }
}
}  // namespace engibot_robot_control_reference

PLUGINLIB_EXPORT_CLASS(engibot_robot_control_reference::RobotController, controller_interface::ControllerInterface)
