#include "vision/vision_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace vision
{
namespace
{
std::int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wrap_to_pi(double a)
{
  return std::remainder(a, 6.28318530717958647692);
}

template<typename T>
T get_or_declare(
  rclcpp::Node & node,
  const std::string & name,
  const T & default_value)
{
  if (node.has_parameter(name)) {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, default_value);
}
}  // namespace

VisionNode::VisionNode()
: Node("vision_node")
{
  yaw_joint_ = get_or_declare(*this, "yaw_joint", std::string("gantry_yaw_joint"));
  pitch_joint_ = get_or_declare(*this, "pitch_joint", std::string("gantry_pitch_joint"));
  vision_topic_ = get_or_declare(*this, "vision_topic", std::string("/vision/target"));
  enable_topic_ = get_or_declare(*this, "enable_topic", std::string("/vision/enable"));
  fire_topic_ = get_or_declare(*this, "fire_topic", std::string("/vision/fire"));
  heartbeat_topic_ = get_or_declare(
    *this, "heartbeat_topic", std::string("/robot/actuation_enabled"));
  yaw_target_topic_ = get_or_declare(
    *this, "yaw_target_topic", std::string("/gantry_yaw/target"));
  pitch_target_topic_ = get_or_declare(
    *this, "pitch_target_topic", std::string("/gantry_pitch/target"));
  shoot_cmd_topic_ = get_or_declare(
    *this, "shoot_cmd_topic", std::string("/shoot/cmd"));
  aim_topic_ = get_or_declare(*this, "aim_topic", std::string("/vision/aim"));

  publish_rate_hz_ = get_or_declare(*this, "publish_rate_hz", 50.0);
  vision_timeout_ = get_or_declare(*this, "vision_timeout", 0.2);
  heartbeat_timeout_ = get_or_declare(*this, "heartbeat_timeout", 0.2);

  yaw_sign_ = get_or_declare(*this, "yaw_sign", 1.0);
  yaw_offset_ = get_or_declare(*this, "yaw_offset", 0.0);
  pitch_sign_ = get_or_declare(*this, "pitch_sign", 1.0);
  pitch_offset_ = get_or_declare(*this, "pitch_offset", 0.0);
  pitch_min_ = get_or_declare(*this, "pitch_min", -0.3);
  pitch_max_ = get_or_declare(*this, "pitch_max", 0.3);
  aim_tolerance_ = get_or_declare(*this, "aim_tolerance", 0.03);

  aim_kp_ = get_or_declare(*this, "aim_kp", 2.0);
  max_yaw_rate_ = get_or_declare(*this, "max_yaw_rate", 1.0);
  max_pitch_rate_ = get_or_declare(*this, "max_pitch_rate", 0.8);

  shoot_stop_cmd_ = get_or_declare(*this, "shoot_stop_cmd", 0);
  shoot_ready_cmd_ = get_or_declare(*this, "shoot_ready_cmd", 1);
  shoot_fire_cmd_ = get_or_declare(*this, "shoot_fire_cmd", 3);

  vision_sub_ = create_subscription<engibot_interfaces::msg::VisionToGimbal>(
    vision_topic_, 10,
    [this](const engibot_interfaces::msg::VisionToGimbal::SharedPtr msg) {on_vision(msg);});

  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_joint_state(msg);});

  enable_sub_ = create_subscription<std_msgs::msg::Bool>(
    enable_topic_, 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {enable_ = msg->data;});

  fire_sub_ = create_subscription<std_msgs::msg::Bool>(
    fire_topic_, 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {fire_ = msg->data;});

  // heartbeat_topic 置空串 = 不检查心跳（k2 无 /robot/actuation_enabled 发布者）。
  if (!heartbeat_topic_.empty()) {
    heartbeat_sub_ = create_subscription<std_msgs::msg::Bool>(
      heartbeat_topic_, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        heartbeat_ = msg->data;
        heartbeat_stamp_ns_ = steady_now_ns();
      });
  }

  yaw_pub_ = create_publisher<std_msgs::msg::Float64>(yaw_target_topic_, 1);
  pitch_pub_ = create_publisher<std_msgs::msg::Float64>(pitch_target_topic_, 1);
  shoot_pub_ = create_publisher<std_msgs::msg::UInt8>(shoot_cmd_topic_, 10);
  aim_pub_ = create_publisher<engibot_interfaces::msg::VisionAim>(aim_topic_, 10);

  const auto period_ms = std::max(
    1, static_cast<int>(1000.0 / std::max(1.0, publish_rate_hz_)));
  timer_ = create_wall_timer(
    std::chrono::milliseconds(period_ms), [this]() {update();});

  RCLCPP_INFO(
    get_logger(),
    "vision ready: yaw_joint=%s pitch_joint=%s vision=%s enable=%s fire=%s",
    yaw_joint_.c_str(), pitch_joint_.c_str(), vision_topic_.c_str(),
    enable_topic_.c_str(), fire_topic_.c_str());
}

void VisionNode::on_vision(const engibot_interfaces::msg::VisionToGimbal::SharedPtr msg)
{
  vision_mode_ = msg->mode;
  vision_yaw_ = msg->yaw;
  vision_pitch_ = msg->pitch;
  vision_stamp_ns_ = steady_now_ns();
  have_vision_ = true;
}

void VisionNode::on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    if (msg->name[i] == yaw_joint_) {
      yaw_pos_ = msg->position[i];
    } else if (msg->name[i] == pitch_joint_) {
      pitch_pos_ = msg->position[i];
    }
  }
}

void VisionNode::update()
{
  const auto now = steady_now_ns();
  const bool joints_ok = std::isfinite(yaw_pos_) && std::isfinite(pitch_pos_);
  const bool heartbeat_ok = heartbeat_topic_.empty() || (heartbeat_ &&
    (now - heartbeat_stamp_ns_) <= static_cast<std::int64_t>(heartbeat_timeout_ * 1e9));
  const bool vision_fresh = have_vision_ &&
    (now - vision_stamp_ns_) <= static_cast<std::int64_t>(vision_timeout_ * 1e9);

  double yaw_target = yaw_pos_;
  double pitch_target = pitch_pos_;
  uint8_t shoot_cmd = static_cast<uint8_t>(shoot_stop_cmd_);

  // k2 新框架附加输出：给 engibot_manager 的发射头速度指令（旧接口原样保留）。
  bool aim_active = false;
  double aim_pitch_rate = 0.0;
  double aim_yaw_rate = 0.0;

  if (joints_ok && enable_ && heartbeat_ok && vision_fresh && vision_mode_ != 0) {
    const double mapped_yaw = yaw_sign_ * vision_yaw_ + yaw_offset_;
    yaw_target = yaw_pos_ + wrap_to_pi(mapped_yaw - yaw_pos_);
    pitch_target = std::clamp(
      pitch_sign_ * vision_pitch_ + pitch_offset_, pitch_min_, pitch_max_);

    const double yaw_err = wrap_to_pi(yaw_target - yaw_pos_);
    const double pitch_err = pitch_target - pitch_pos_;
    const bool aimed = std::abs(yaw_err) < aim_tolerance_ &&
      std::abs(pitch_err) < aim_tolerance_;

    if (vision_mode_ == 2 && fire_ && aimed) {
      shoot_cmd = static_cast<uint8_t>(shoot_fire_cmd_);
    } else {
      shoot_cmd = static_cast<uint8_t>(shoot_ready_cmd_);
    }

    aim_active = true;
    aim_yaw_rate = std::clamp(aim_kp_ * yaw_err, -max_yaw_rate_, max_yaw_rate_);
    aim_pitch_rate = std::clamp(aim_kp_ * pitch_err, -max_pitch_rate_, max_pitch_rate_);
  }

  if (joints_ok) {
    std_msgs::msg::Float64 yaw_msg;
    yaw_msg.data = yaw_target;
    yaw_pub_->publish(yaw_msg);

    std_msgs::msg::Float64 pitch_msg;
    pitch_msg.data = pitch_target;
    pitch_pub_->publish(pitch_msg);
  }

  std_msgs::msg::UInt8 cmd_msg;
  cmd_msg.data = shoot_cmd;
  shoot_pub_->publish(cmd_msg);

  engibot_interfaces::msg::VisionAim aim_msg;
  aim_msg.header.stamp = this->now();
  aim_msg.active = aim_active;
  aim_msg.pitch_rate = aim_pitch_rate;
  aim_msg.yaw_rate = aim_yaw_rate;
  aim_msg.fire_mode = shoot_cmd;
  aim_pub_->publish(aim_msg);
}

}  // namespace vision


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<vision::VisionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
