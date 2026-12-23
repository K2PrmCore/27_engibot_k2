#include "engibot_input/et08_decoder.hpp"

#include <algorithm>
#include <stdexcept>

namespace engibot_input {

namespace {

// Ref: 27_engibot_ref/ros2_ws/src/serial_driver/src/codec/et08_decoder.cpp
constexpr uint8_t kSbusHeader = 0x0F;
constexpr uint8_t kSbusFlagFrameLost = 1U << 2;
constexpr uint8_t kSbusFlagFailSafe = 1U << 3;
constexpr uint16_t kEt08Min = 353;
constexpr uint16_t kEt08Max = 1694;
constexpr uint16_t kEt08Center = 1024;
constexpr int16_t kEt08RockerRange = 671;

}  // namespace

Et08Decoder::Et08Decoder(int lost_frame_limit)
{
    set_lost_frame_limit(lost_frame_limit);
}

void Et08Decoder::reset()
{
    rx_buffer_.clear();
    consecutive_lost_frames_ = 0;
}

void Et08Decoder::set_lost_frame_limit(int lost_frame_limit)
{
    lost_frame_limit_ = lost_frame_limit > 0 ? lost_frame_limit : 1;
}

std::vector<Et08Sample> Et08Decoder::feed(const uint8_t * data, std::size_t size)
{
    std::vector<Et08Sample> samples;
    if (data == nullptr || size == 0) {
        return samples;
    }

    rx_buffer_.insert(rx_buffer_.end(), data, data + size);

    while (true) {
        const auto header_it = std::find(rx_buffer_.begin(), rx_buffer_.end(), kSbusHeader);
        if (header_it == rx_buffer_.end()) {
            rx_buffer_.clear();
            return samples;
        }
        if (header_it != rx_buffer_.begin()) {
            rx_buffer_.erase(rx_buffer_.begin(), header_it);
        }
        if (rx_buffer_.size() < kSbusFrameSize) {
            return samples;
        }
        if (!valid_end_byte(rx_buffer_[kSbusFrameSize - 1])) {
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        std::array<uint8_t, kSbusFrameSize> frame{};
        std::copy_n(rx_buffer_.begin(), kSbusFrameSize, frame.begin());
        Et08Sample sample;
        bool fail_safe = false;
        bool frame_lost = false;
        if (decode_frame(frame, consecutive_lost_frames_, lost_frame_limit_,
                sample, fail_safe, frame_lost)) {
            samples.push_back(sample);
        }
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + kSbusFrameSize);
    }
}

bool Et08Decoder::decode_frame(
    const std::array<uint8_t, kSbusFrameSize> & frame,
    int & consecutive_lost_frames,
    int lost_frame_limit,
    Et08Sample & sample,
    bool & fail_safe,
    bool & frame_lost)
{
    sample = Et08Sample{};
    fail_safe = false;
    frame_lost = false;
    if (frame[0] != kSbusHeader || !valid_end_byte(frame[kSbusFrameSize - 1]) ||
        lost_frame_limit <= 0) {
        return false;
    }

    Et08Sample decoded;
    // SBUS channel order: ch0 right X, ch1 right Y, ch2 left Y, ch3 left X.
    decoded.right_stick_x = static_cast<int16_t>(unpack_channel(frame.data(), 0)) -
        static_cast<int16_t>(kEt08Center);
    decoded.right_stick_y = static_cast<int16_t>(unpack_channel(frame.data(), 1)) -
        static_cast<int16_t>(kEt08Center);
    decoded.left_stick_y = static_cast<int16_t>(unpack_channel(frame.data(), 2)) -
        static_cast<int16_t>(kEt08Center);
    decoded.left_stick_x = static_cast<int16_t>(unpack_channel(frame.data(), 3)) -
        static_cast<int16_t>(kEt08Center);

    if (!valid_stick(decoded.right_stick_x) || !valid_stick(decoded.right_stick_y) ||
        !valid_stick(decoded.left_stick_y) || !valid_stick(decoded.left_stick_x)) {
        decoded.right_stick_x = 0;
        decoded.right_stick_y = 0;
        decoded.left_stick_x = 0;
        decoded.left_stick_y = 0;
    }

    decoded.sa = decode_switch(unpack_channel(frame.data(), 4));
    // SB 与 SC 同为三档开关（1=MIN、2=MAX、3=CENTER）；禁止按两档/按键语义解析。
    decoded.sb = decode_switch(unpack_channel(frame.data(), 5));
    decoded.sc = decode_switch(unpack_channel(frame.data(), 6));
    decoded.sd = decode_switch(unpack_channel(frame.data(), 7));

    const uint8_t flags = frame[23];
    frame_lost = (flags & kSbusFlagFrameLost) != 0U;
    fail_safe = (flags & kSbusFlagFailSafe) != 0U;
    if (frame_lost || fail_safe) {
        consecutive_lost_frames = std::min(consecutive_lost_frames + 1, lost_frame_limit);
    } else {
        consecutive_lost_frames = 0;
    }

    // Fail-safe is an immediate output revocation; FRAME_LOST is tolerated
    // only while the sustained bad-frame count is below lost_frame_limit.
    decoded.is_online = switches_online(decoded) && !fail_safe &&
        (!frame_lost || consecutive_lost_frames < lost_frame_limit);
    if (!decoded.is_online) {
        decoded.right_stick_x = 0;
        decoded.right_stick_y = 0;
        decoded.left_stick_x = 0;
        decoded.left_stick_y = 0;
    }
    sample = decoded;
    return true;
}

bool Et08Decoder::link_is_fresh(
    int64_t last_frame_at_ns,
    int64_t now_ns,
    int64_t timeout_ns) noexcept
{
    return last_frame_at_ns > 0 && timeout_ns > 0 && now_ns >= last_frame_at_ns &&
        now_ns - last_frame_at_ns <= timeout_ns;
}

uint16_t Et08Decoder::unpack_channel(const uint8_t * frame, std::size_t channel)
{
    if (channel >= 16) {
        throw std::out_of_range("SBUS 通道索引必须小于 16");
    }
    const std::size_t bit_index = channel * 11U;
    const std::size_t byte_index = 1U + bit_index / 8U;
    const std::size_t shift = bit_index % 8U;
    uint32_t word = static_cast<uint32_t>(frame[byte_index]);
    word |= static_cast<uint32_t>(frame[byte_index + 1]) << 8;
    word |= static_cast<uint32_t>(frame[byte_index + 2]) << 16;
    return static_cast<uint16_t>((word >> shift) & 0x07FF);
}

uint8_t Et08Decoder::decode_switch(uint16_t raw)
{
    if (raw == kEt08Min) {
        return kSwitchLow;
    }
    if (raw == kEt08Max) {
        return kSwitchHigh;
    }
    if (raw == kEt08Center) {
        return kSwitchCenter;
    }
    return 0;
}

bool Et08Decoder::valid_end_byte(uint8_t value)
{
    return value == 0x00 || value == 0x04 || value == 0x14 ||
        value == 0x24 || value == 0x34;
}

bool Et08Decoder::valid_stick(int16_t value)
{
    return value >= -kEt08RockerRange && value <= kEt08RockerRange;
}

bool Et08Decoder::switches_online(const Et08Sample & sample)
{
    // SA/SD 物理两档：只有 1/2 合法；接收机失联时中位 1024 解码为 3，判离线。
    // SB/SC 物理三档：1/2/3 均为合法档位；无效原始值解码为 0 也判离线。
    return is_two_position_switch(sample.sa) &&
        is_two_position_switch(sample.sd) &&
        is_three_position_switch(sample.sb) &&
        is_three_position_switch(sample.sc);
}

}  // namespace engibot_input