#include "serial_driver/codec/vision_encoder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "serial_driver/codec/crc.hpp"

namespace serial_driver
{
namespace
{
template<typename T>
T get_or_declare(rclcpp::Node & node, const std::string & name, const T & default_value)
{
    if (!node.has_parameter(name)) {
        node.declare_parameter<T>(name, default_value);
    }
    return node.get_parameter(name).get_value<T>();
}
}  // namespace

void VisionEncoder::configure(
    rclcpp::Node & node, const std::vector<std::string> & topics, SendCallback send)
{
    if (topics.size() != 2) {
        throw std::invalid_argument(
            "vision_encoder requires 2 TX topics: joint_states and enable");
    }
    if (!send) {
        throw std::invalid_argument("vision_encoder requires a valid SendCallback");
    }

    logger_ = node.get_logger();
    send_ = std::move(send);

    yaw_joint_ = get_or_declare<std::string>(node, "yaw_joint", "gantry_yaw_joint");
    pitch_joint_ = get_or_declare<std::string>(node, "pitch_joint", "gantry_pitch_joint");
    enemy_color_ = get_or_declare<int>(node, "enemy_color", 0);
    bullet_speed_ = get_or_declare<double>(node, "bullet_speed", 15.0);
    send_rate_hz_ = get_or_declare<double>(node, "send_rate_hz", 50.0);
    yaw_sign_ = get_or_declare<double>(node, "yaw_sign", 1.0);
    pitch_sign_ = get_or_declare<double>(node, "pitch_sign", 1.0);
    yaw_offset_ = get_or_declare<double>(node, "yaw_offset", 0.0);
    pitch_offset_ = get_or_declare<double>(node, "pitch_offset", 0.0);

    joint_sub_ = node.create_subscription<sensor_msgs::msg::JointState>(
        topics[0], 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_joint_state(msg);});
    enable_sub_ = node.create_subscription<std_msgs::msg::Bool>(
        topics[1], 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {on_enable(msg);});

    const int period_ms = std::max(
        1, static_cast<int>(1000.0 / std::max(1.0, send_rate_hz_)));
    timer_ = node.create_wall_timer(
        std::chrono::milliseconds(period_ms), [this]() {send_frame();});

    RCLCPP_INFO(
        logger_, "Vision encoder ready: joint_states=%s enable=%s period=%d ms",
        topics[0].c_str(), topics[1].c_str(), period_ms);
}

void VisionEncoder::on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
        if (i >= msg->position.size()) {
            break;
        }
        const double pos = msg->position[i];
        const double vel = (i < msg->velocity.size()) ? msg->velocity[i] : 0.0;
        if (!std::isfinite(pos) || !std::isfinite(vel)) {
            continue;   // NaN/Inf 直接跳过，不存
        }
        if (msg->name[i] == yaw_joint_) {
            yaw_pos_ = pos;
            yaw_vel_ = vel;
            have_yaw_ = true;
        } else if (msg->name[i] == pitch_joint_) {
            pitch_pos_ = pos;
            pitch_vel_ = vel;
            have_pitch_ = true;
        }
    }
}

void VisionEncoder::on_enable(const std_msgs::msg::Bool::SharedPtr msg)
{
    enable_.store(msg->data);
}

GimbalToVisionFrame VisionEncoder::make_frame()
{
    double yaw = 0.0, pitch = 0.0, yaw_vel = 0.0, pitch_vel = 0.0;
    bool have_joints = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        have_joints = have_yaw_ && have_pitch_ &&
            std::isfinite(yaw_pos_) && std::isfinite(pitch_pos_) &&
            std::isfinite(yaw_vel_) && std::isfinite(pitch_vel_);
        yaw = yaw_sign_ * yaw_pos_ + yaw_offset_;
        pitch = pitch_sign_ * pitch_pos_ + pitch_offset_;
        yaw_vel = yaw_sign_ * yaw_vel_;
        pitch_vel = pitch_sign_ * pitch_vel_;
    }
    if (!have_joints) {
        yaw = 0.0;
        pitch = 0.0;
        yaw_vel = 0.0;
        pitch_vel = 0.0;
    }

    GimbalToVisionFrame frame;
    std::memset(&frame, 0, sizeof(frame));
    frame.head[0] = kHead0;
    frame.head[1] = kHead1;
    frame.mode = static_cast<uint8_t>((enable_.load() && have_joints) ? 1 : 0);
    frame.enemy_color = static_cast<uint8_t>(enemy_color_);

    const double cy = std::cos(0.5 * yaw);
    const double sy = std::sin(0.5 * yaw);
    const double cp = std::cos(0.5 * pitch);
    const double sp = std::sin(0.5 * pitch);
    frame.q[0] = static_cast<float>(cy * cp);
    frame.q[1] = static_cast<float>(-sy * sp);
    frame.q[2] = static_cast<float>(cy * sp);
    frame.q[3] = static_cast<float>(sy * cp);

    frame.yaw_vel = static_cast<float>(have_joints ? yaw_vel : 0.0);
    frame.pitch_vel = static_cast<float>(have_joints ? pitch_vel : 0.0);
    frame.bullet_speed = static_cast<float>(bullet_speed_);
    frame.bullet_count = 0;

    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    frame.timestamp = static_cast<uint32_t>((ns / 10000) & 0xFFFFFFFFLL);
    crc16::Append_CRC16_Check_Sum(
        reinterpret_cast<uint8_t *>(&frame), static_cast<uint32_t>(sizeof(frame)));
    return frame;
}

void VisionEncoder::send_frame()
{
    const GimbalToVisionFrame frame = make_frame();
    const uint8_t * bytes = reinterpret_cast<const uint8_t *>(&frame);
    send_(std::vector<uint8_t>(bytes, bytes + sizeof(frame)));
}

}  // namespace serial_driver