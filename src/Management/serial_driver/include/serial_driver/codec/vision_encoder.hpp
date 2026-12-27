#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "serial_driver/codec.hpp"

namespace serial_driver
{

#pragma pack(push, 1)
struct GimbalToVisionFrame
{
    uint8_t head[2];
    uint8_t mode;
    uint8_t enemy_color;
    float q[4];
    float yaw_vel;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint32_t timestamp;
    uint16_t crc16;
};
#pragma pack(pop)

static_assert(sizeof(GimbalToVisionFrame) == 40, "GimbalToVisionFrame must be 40 bytes");

class VisionEncoder final : public TxCodec
{
public:
    static constexpr uint8_t kHead0 = 0x53; //S
    static constexpr uint8_t kHead1 = 0x50; //P

    VisionEncoder() = default;
    ~VisionEncoder() override = default;

    void configure(
        rclcpp::Node & node, const std::vector<std::string> & topics, SendCallback send) override;

private:
    void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);
    void on_enable(const std_msgs::msg::Bool::SharedPtr msg);
    void send_frame();
    GimbalToVisionFrame make_frame();

    rclcpp::Logger logger_ = rclcpp::get_logger("vision_encoder");
    SendCallback send_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;

    std::mutex state_mutex_;
    double yaw_pos_{0.0};
    double pitch_pos_{0.0};
    double yaw_vel_{0.0};
    double pitch_vel_{0.0};
    bool have_yaw_{false};
    bool have_pitch_{false};
    std::atomic<bool> enable_{false};

    std::string yaw_joint_;
    std::string pitch_joint_;
    int enemy_color_{0};
    double bullet_speed_{15.0};
    double send_rate_hz_{50.0};
    double yaw_sign_{1.0};
    double pitch_sign_{1.0};
    double yaw_offset_{0.0};
    double pitch_offset_{0.0};
};

}  // namespace serial_driver