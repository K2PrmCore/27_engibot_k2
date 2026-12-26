#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "engibot_interfaces/msg/vision_aim.hpp"
#include "engibot_interfaces/msg/vision_to_gimbal.hpp"

namespace vision
{

class VisionNode : public rclcpp::Node
{
public:
  VisionNode();

private:
  void on_vision(const engibot_interfaces::msg::VisionToGimbal::SharedPtr msg);
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);
  void update();

  std::string yaw_joint_;
  std::string pitch_joint_;
  std::string vision_topic_;
  std::string enable_topic_;
  std::string fire_topic_;
  std::string heartbeat_topic_;
  std::string yaw_target_topic_;
  std::string pitch_target_topic_;
  std::string shoot_cmd_topic_;
  // k2 新框架：engibot_manager 只在 /robot/control 上收命令，自瞄额外输出一路速度指令。
  std::string aim_topic_;

  double publish_rate_hz_{50.0};
  double vision_timeout_{0.2};
  double heartbeat_timeout_{0.2};
  double yaw_sign_{1.0};
  double yaw_offset_{0.0};
  double pitch_sign_{1.0};
  double pitch_offset_{0.0};
  double pitch_min_{-0.3};
  double pitch_max_{0.3};
  double aim_tolerance_{0.03};

  // k2 新框架：VisionAim 用的比例导引参数（旧输出接口不需要）
  double aim_kp_{2.0};
  double max_yaw_rate_{1.0};
  double max_pitch_rate_{0.8};

  int shoot_stop_cmd_{0};
  int shoot_ready_cmd_{1};
  int shoot_fire_cmd_{3};

  double yaw_pos_{std::numeric_limits<double>::quiet_NaN()};
  double pitch_pos_{std::numeric_limits<double>::quiet_NaN()};
  uint8_t vision_mode_{0};
  double vision_yaw_{0.0};
  double vision_pitch_{0.0};
  std::int64_t vision_stamp_ns_{0};
  bool have_vision_{false};
  bool enable_{false};
  bool fire_{false};
  bool heartbeat_{false};
  std::int64_t heartbeat_stamp_ns_{0};

  rclcpp::Subscription<engibot_interfaces::msg::VisionToGimbal>::SharedPtr vision_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fire_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr heartbeat_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr shoot_pub_;
  rclcpp::Publisher<engibot_interfaces::msg::VisionAim>::SharedPtr aim_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace vision
