#ifndef ENGIBOT_ROBOT_CONTROL_REFERENCE_ROBOT_CONTROLLER_HPP_
#define ENGIBOT_ROBOT_CONTROL_REFERENCE_ROBOT_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>

#include "controller_interface/controller_interface.hpp"
#include "engibot_operator_reference/msg/control_status.hpp"
#include "engibot_operator_reference/msg/operator_command.hpp"
#include "engibot_robot_control_reference/profile.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace engibot_robot_control_reference
{
class RobotController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Clock = std::chrono::steady_clock;
  using Command = engibot_operator_reference::msg::OperatorCommand;
  using Status = engibot_operator_reference::msg::ControlStatus;
  using JointVector = engibot_arm_model_reference::JointVector;
  enum Branch : std::size_t { Chassis, Gimbal, Arm, Effector };
  static constexpr std::array<const char *, 6> kCommandFields{
    "position", "velocity", "effort", "kp", "kd", "enable"};
  static constexpr std::array<const char *, 5> kStateFields{
    "position", "velocity", "effort", "feedback_age", "error_label"};

  struct OperatorSample
  {
    Clock::time_point received{};
    std::int64_t stamp_ns{};
    std::uint64_t epoch{};
    bool valid{}, authorized{}, released{}, drive_selected{}, arm_selected{};
    DriveMode drive_mode{DriveMode::Manual};
    std::uint8_t arm_mode{};
    std::int8_t effector_direction{};
    double chassis_vx{}, chassis_vy{}, gimbal_yaw_rate{};
    std::array<double, 6> arm_twist{};
  };
  struct ImuSample
  {
    Clock::time_point received{};
    std::int64_t stamp_ns{};
    bool valid{};
    double yaw{}, yaw_rate{};
  };
  struct JointState
  {
    double position{}, velocity{}, effort{};
    bool healthy{};
  };
  struct JointCommand
  {
    double position{}, velocity{}, effort{}, kp{}, kd{};
    bool enable{};
  };

  void receive_operator(const Command &);
  void receive_imu(const sensor_msgs::msg::Imu &);
  void update_authority(const OperatorSample &, bool fresh);
  bool permit(Branch branch, bool configured, bool healthy);
  void fault(Branch branch, std::uint8_t reason);
  void reset_motion();
  void read_joints();
  void write_joints();
  void observe_wheels(double dt);
  void update_chassis(const OperatorSample &, bool world_usable, double dt);
  void update_gimbal(const OperatorSample &, const ImuSample &, bool world_usable, double dt);
  void update_arm(const OperatorSample &, double dt);
  void update_effector(const OperatorSample &, double dt);
  void publish(const rclcpp::Time &, const OperatorSample &, bool world_usable, double dt);

  Profile profile_{};
  SwerveKinematics swerve_;
  ChassisReference chassis_reference_;
  engibot_arm_model_reference::ArmModel arm_model_;
  WheelOdometry odometry_{};
  BodyTwist chassis_body_reference_{};
  std::array<ModuleState, kModules> modules_{};
  std::array<JointState, kJoints> joint_state_{};
  std::array<JointCommand, kJoints> joint_command_{};
  std::array<std::array<std::size_t, kCommandFields.size()>, kJoints> cmd_index_{};
  std::array<std::array<std::size_t, kStateFields.size()>, kJoints> state_index_{};
  bool interfaces_bound_{}, wheels_observed_{}, release_observed_{}, operator_drive_world_{};
  std::uint64_t armed_epoch_{};
  Clock::time_point activated_at_{};
  std::array<std::uint64_t, 4> fault_epoch_{};
  std::array<std::uint8_t, 4> branch_status_{}, fault_reason_{};

  bool gimbal_latched_{}, gimbal_world_{};
  double gimbal_yaw_reference_{}, gimbal_rate_reference_{};
  bool arm_latched_{};
  std::uint8_t arm_mode_{};
  JointVector arm_position_reference_{JointVector::Zero()};
  bool effector_latched_{};
  double effector_position_reference_{};
  double publish_elapsed_{};

  realtime_tools::RealtimeBuffer<OperatorSample> operator_buffer_;
  realtime_tools::RealtimeBuffer<ImuSample> imu_buffer_;
  rclcpp::Subscription<Command>::SharedPtr operator_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> odom_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> tf_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>> body_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Status>> status_publisher_;
};
}  // namespace engibot_robot_control_reference

#endif
