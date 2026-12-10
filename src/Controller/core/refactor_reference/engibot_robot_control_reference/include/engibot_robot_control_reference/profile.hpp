#ifndef ENGIBOT_ROBOT_CONTROL_REFERENCE_PROFILE_HPP_
#define ENGIBOT_ROBOT_CONTROL_REFERENCE_PROFILE_HPP_

#include <array>
#include <cstddef>
#include <string>

#include "engibot_arm_model_reference/arm_model.hpp"
#include "engibot_robot_control_reference/swerve.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace engibot_robot_control_reference
{
inline constexpr std::size_t kGimbal = 8, kArm = 9, kEffector = 15, kJoints = 16;

struct JointCalibration
{
  double scale{};      // joint rad per direction-corrected driver rad
  double zero{};       // joint angle at driver position zero [rad]
  double speed{};      // joint-side maximum command rate [rad/s]
  bool verified{};     // independent acknowledgment of scale, zero and speed
};

struct GimbalProfile
{
  double position_gain{}, velocity_gain{}, acceleration{};
  double lower{}, upper{};  // relative yaw travel [rad]
  bool continuous{};
  std::string imu_topic, imu_frame;
  double imu_sign{}, imu_offset{}, imu_timeout{};
};

struct ArmProfile
{
  using Vector = engibot_arm_model_reference::JointVector;
  Vector lower{Vector::Zero()}, upper{Vector::Zero()};
  Vector kp{Vector::Zero()}, kd{Vector::Zero()}, gravity_scale{Vector::Zero()};
  Vector max_effort{Vector::Zero()};
  double dls_damping{}, tracking_error{};
  bool level_base{};
};

struct EffectorProfile
{
  double open{}, closed{}, lower{}, upper{}, kp{}, kd{};
};

struct Profile
{
  std::array<std::string, kJoints> names;
  std::array<JointCalibration, kJoints> joints{};
  std::array<Module, kModules> modules{};
  std::array<double, kModules> drive_kd{}, steer_kd{};
  DrivePolicy drive{};
  GimbalProfile gimbal{};
  ArmProfile arm{};
  EffectorProfile effector{};
  double radius{}, steer_position_gain{}, linear_acceleration{};
  double command_timeout{}, feedback_timeout{}, max_period{}, publish_period{};
  bool mock{}, publish_tf{};
  bool drive_enabled{}, gimbal_enabled{}, arm_enabled{}, effector_enabled{};

  static void declare(rclcpp_lifecycle::LifecycleNode & node);
  bool load(rclcpp_lifecycle::LifecycleNode & node);
};
}  // namespace engibot_robot_control_reference

#endif
