#pragma once

#include <rclcpp/rclcpp.hpp>
#include "engibot_interfaces/msg/vision_to_gimbal.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

#include "serial_driver/codec.hpp"

namespace serial_driver
{

#pragma pack(push, 1)
struct VisionToGimbalFrame
{
    uint8_t head[2];
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint32_t timestamp;
    uint16_t crc16;
};
#pragma pack(pop)

static_assert(sizeof(VisionToGimbalFrame) == 33, "VisionToGimbalFrame must be 33 bytes");

class VisionDecoder final : public RxCodec
{
public:
    using Msg = engibot_interfaces::msg::VisionToGimbal;
    static constexpr uint8_t kHead0 = 0x53; //S
    static constexpr uint8_t kHead1 = 0x50; //P
    static constexpr std::size_t kFrameSize = sizeof(VisionToGimbalFrame);
    static_assert(kFrameSize == 33, "VisionToGimbalFrame must be 33 bytes");

    VisionDecoder() = default;
    ~VisionDecoder() override = default;

    void configure(rclcpp::Node & node, const std::vector<std::string> & topics) override;
    void feed(const uint8_t * data, size_t size) override;

private:
    static Msg toRosMessage(const VisionToGimbalFrame & frame);

    rclcpp::Publisher<Msg>::SharedPtr publisher_;
    std::vector<uint8_t> rx_buffer_;
    rclcpp::Logger logger_ = rclcpp::get_logger("vision_decoder");
};

}  // namespace serial_driver