#ifndef ENGIBOT_INPUT__GAMEPAD_PROTOCOL_HPP_
#define ENGIBOT_INPUT__GAMEPAD_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

// Versioned little-endian UDP frame sent by the gamepad capture tools
// (Linux joydev or Windows XInput).
// Layout (48 bytes):
//   0  uint32 magic "EGPB"
//   4  uint8  version (2)
//   5  uint8  flags (bit 0 connected, other bits zero)
//   6  uint8  controller index (0..3)
//   7  uint8  reserved (0)
//   8  uint64 session (nonzero, Unix epoch ns at sender start, increasing)
//   16 uint64 sequence (nonzero, +1 per datagram within one session)
//   24 uint64 disable_seq (monotonic event counter, 0 until first event; increments at B press edge or
//            controller disconnect and persists on every later frame)
//   32 uint16 buttons (XInput XINPUT_GAMEPAD_BUTTONS mask)
//   34 uint8  left_trigger (0..255)
//   35 uint8  right_trigger (0..255)
//   36 int16  left_stick_x (-32768..32767)
//   38 int16  left_stick_y
//   40 int16  right_stick_x
//   42 int16  right_stick_y
//   44 uint32 CRC32 (IEEE 802.3 / zlib) over bytes 0..43
namespace engibot_input {

inline constexpr uint8_t kGamepadProtocolVersion = 2;
inline constexpr std::size_t kGamepadFrameSize = 48;
inline constexpr uint32_t kGamepadFrameMagic = 0x42504745U;  // bytes E G P B
inline constexpr uint8_t kGamepadFlagConnected = 0x01U;
inline constexpr uint8_t kGamepadMaxControllerIndex = 3;

namespace gamepad_button {
inline constexpr uint16_t kDpadUp = 1U << 0;
inline constexpr uint16_t kDpadDown = 1U << 1;
inline constexpr uint16_t kDpadLeft = 1U << 2;
inline constexpr uint16_t kDpadRight = 1U << 3;
inline constexpr uint16_t kStart = 1U << 4;
inline constexpr uint16_t kBack = 1U << 5;
inline constexpr uint16_t kLeftThumb = 1U << 6;
inline constexpr uint16_t kRightThumb = 1U << 7;
inline constexpr uint16_t kLeftShoulder = 1U << 8;
inline constexpr uint16_t kRightShoulder = 1U << 9;
inline constexpr uint16_t kA = 1U << 12;
inline constexpr uint16_t kB = 1U << 13;
inline constexpr uint16_t kX = 1U << 14;
inline constexpr uint16_t kY = 1U << 15;
inline constexpr uint16_t kKnownMask = kDpadUp | kDpadDown | kDpadLeft | kDpadRight |
    kStart | kBack | kLeftThumb | kRightThumb | kLeftShoulder | kRightShoulder |
    kA | kB | kX | kY;
}  // namespace gamepad_button

struct GamepadState {
    bool connected{false};
    uint8_t controller{0};
    uint16_t buttons{0};
    uint8_t left_trigger{0};
    uint8_t right_trigger{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
};

struct GamepadPacket {
    uint64_t session{0};
    uint64_t sequence{0};
    uint64_t disable_seq{0};
    GamepadState state{};
};

// Accept only loopback, RFC1918 private, or IPv4 link-local addresses so the
// UDP endpoint stays on the local Windows/WSL host by default.
bool is_local_ipv4(uint32_t address_host_order) noexcept;

uint32_t gamepad_crc32(const uint8_t * data, std::size_t size) noexcept;

bool encode_gamepad_packet(
    const GamepadPacket & packet,
    std::array<uint8_t, kGamepadFrameSize> & out) noexcept;

bool decode_gamepad_packet(
    const uint8_t * data,
    std::size_t size,
    GamepadPacket & out) noexcept;

// UDP receive-side ordering, session, and freshness state. Pure state machine,
// so protocol regression tests need no sockets or hardware.
class GamepadStream {
public:
    enum class IngestResult {
        kRejected,
        kAccepted,
        kNewSession,
    };

    // Rejects malformed, duplicate, out-of-order, and stale old-session
    // packets without touching stored state or freshness.
    IngestResult ingest(const uint8_t * data, std::size_t size, int64_t now_ns) noexcept;

    bool online(int64_t now_ns, int64_t timeout_ns) const noexcept;
    bool has_session() const { return has_session_; }
    bool has_packet() const { return has_packet_; }
    uint64_t session() const { return session_; }
    uint64_t last_sequence() const { return last_sequence_; }
    const GamepadPacket & packet() const { return packet_; }
    int64_t last_packet_at_ns() const { return last_packet_at_ns_; }
    void reset();

private:
    bool has_session_{false};
    uint64_t session_{0};
    uint64_t last_sequence_{0};
    bool has_packet_{false};
    GamepadPacket packet_{};
    int64_t last_packet_at_ns_{0};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__GAMEPAD_PROTOCOL_HPP_
