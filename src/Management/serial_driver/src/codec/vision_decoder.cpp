#include "serial_driver/codec/vision_decoder.hpp"

#include <cstring>
#include <stdexcept>

#include "serial_driver/codec/crc.hpp"

namespace serial_driver
{

void VisionDecoder::configure(
    rclcpp::Node & node, const std::vector<std::string> & topics)
{
    if (topics.size() != 1) {
        throw std::invalid_argument("vision_decoder requires exactly one RX topic");
    }
    logger_ = node.get_logger();
    publisher_ = node.create_publisher<Msg>(topics[0], 10);
    rx_buffer_.clear();
    RCLCPP_INFO(logger_, "Vision decoder publishing to %s", topics[0].c_str());
}

void VisionDecoder::feed(const uint8_t * data, size_t size)
{
    if (data == nullptr || size == 0) {
        return;
    }

    rx_buffer_.insert(rx_buffer_.end(), data, data + size);

    while (rx_buffer_.size() >= kFrameSize) {
        std::size_t start = rx_buffer_.size();
        for (std::size_t i = 0; i + 1 < rx_buffer_.size(); ++i) {
            if (rx_buffer_[i] == kHead0 && rx_buffer_[i + 1] == kHead1) {
                start = i;
                break;
            }
        }
        if (start == rx_buffer_.size()) {
            rx_buffer_.clear();
            return;
        }
        if (start > 0) {
            rx_buffer_.erase(
                rx_buffer_.begin(),
                rx_buffer_.begin() + static_cast<std::ptrdiff_t>(start));
        }
        if (rx_buffer_.size() < kFrameSize) {
            return;
        }

        if (!crc16::Verify_CRC16_Check_Sum(
                rx_buffer_.data(), static_cast<uint32_t>(kFrameSize)))
        {
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        VisionToGimbalFrame frame;
        std::memcpy(&frame, rx_buffer_.data(), sizeof(frame));
        rx_buffer_.erase(
            rx_buffer_.begin(),
            rx_buffer_.begin() + static_cast<std::ptrdiff_t>(kFrameSize));

        publisher_->publish(toRosMessage(frame));
    }
}

VisionDecoder::Msg VisionDecoder::toRosMessage(const VisionToGimbalFrame & frame)
{
    Msg msg;
    msg.mode = frame.mode;
    msg.yaw = frame.yaw;
    msg.yaw_vel = frame.yaw_vel;
    msg.yaw_acc = frame.yaw_acc;
    msg.pitch = frame.pitch;
    msg.pitch_vel = frame.pitch_vel;
    msg.pitch_acc = frame.pitch_acc;
    msg.timestamp = frame.timestamp;
    return msg;
}

}  // namespace serial_driver