#ifndef ENGIBOT_INPUT__ET08_DECODER_HPP_
#define ENGIBOT_INPUT__ET08_DECODER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

// Ported from 27_engibot_ref/ros2_ws/src/serial_driver/src/codec/et08_decoder.cpp
// (the local reference serial_driver package; see its LICENSE for source terms).
// FAILSAFE now revokes is_online immediately; sustained FRAME_LOST still uses
// the configured consecutive-lost-frame limit.
namespace engibot_input {

// ET08A switch positions decode to low (1), high (2), or center (3).
// Manager defaults: SD1 enables, SD2 releases/disables; receiver center/failsafe
// (3) is not usable and marks the decoded sample offline.
inline constexpr uint8_t kSwitchLow = 1;
inline constexpr uint8_t kSwitchHigh = 2;
inline constexpr uint8_t kSwitchCenter = 3;

struct Et08Sample {
    // Raw SBUS stick counts centered at 1024, valid range -671..671.
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    uint8_t sa{0};
    uint8_t sb{0};
    uint8_t sc{0};
    uint8_t sd{0};
    bool is_online{false};
};

class Et08Decoder {
public:
    static constexpr std::size_t kSbusFrameSize = 25;
    // Raw stick count range; legacy public constant name.
    static constexpr int16_t kRockerRange = 671;

    explicit Et08Decoder(int lost_frame_limit = 10);

    void reset();
    void set_lost_frame_limit(int lost_frame_limit);
    int lost_frame_limit() const { return lost_frame_limit_; }

    // Buffers arbitrary serial chunks, resynchronizes on 0x0F and returns all
    // complete 25-byte frames decoded in order.
    std::vector<Et08Sample> feed(const uint8_t * data, std::size_t size);

    static bool decode_frame(
        const std::array<uint8_t, kSbusFrameSize> & frame,
        int & consecutive_lost_frames,
        int lost_frame_limit,
        Et08Sample & sample,
        bool & fail_safe,
        bool & frame_lost);

    static bool link_is_fresh(
        int64_t last_frame_at_ns,
        int64_t now_ns,
        int64_t timeout_ns) noexcept;

private:
    static uint16_t unpack_channel(const uint8_t * frame, std::size_t channel);
    static uint8_t decode_switch(uint16_t raw);
    static bool valid_end_byte(uint8_t value);
    static bool valid_stick(int16_t value);
    static bool switches_online(const Et08Sample & sample);

    std::vector<uint8_t> rx_buffer_;
    int consecutive_lost_frames_{0};
    int lost_frame_limit_{10};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__ET08_DECODER_HPP_