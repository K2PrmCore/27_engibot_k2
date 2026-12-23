#include "engibot_input/gamepad_protocol.hpp"

namespace engibot_input {

namespace {

constexpr std::size_t kMagicOffset = 0;
constexpr std::size_t kVersionOffset = 4;
constexpr std::size_t kFlagsOffset = 5;
constexpr std::size_t kControllerOffset = 6;
constexpr std::size_t kReservedOffset = 7;
constexpr std::size_t kSessionOffset = 8;
constexpr std::size_t kSequenceOffset = 16;
constexpr std::size_t kDisableSeqOffset = 24;
constexpr std::size_t kButtonsOffset = 32;
constexpr std::size_t kLeftTriggerOffset = 34;
constexpr std::size_t kRightTriggerOffset = 35;
constexpr std::size_t kLeftXOffset = 36;
constexpr std::size_t kLeftYOffset = 38;
constexpr std::size_t kRightXOffset = 40;
constexpr std::size_t kRightYOffset = 42;
constexpr std::size_t kCrcOffset = 44;
constexpr std::size_t kPayloadSize = kCrcOffset;

void put_u16(uint8_t * dst, uint16_t value) noexcept
{
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void put_u32(uint8_t * dst, uint32_t value) noexcept
{
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFU);
}

void put_u64(uint8_t * dst, uint64_t value) noexcept
{
    for (std::size_t index = 0; index < 8; ++index) {
        dst[index] = static_cast<uint8_t>((value >> (index * 8U)) & 0xFFU);
    }
}

uint16_t get_u16(const uint8_t * src) noexcept
{
    return static_cast<uint16_t>(src[0]) |
        (static_cast<uint16_t>(src[1]) << 8);
}

uint32_t get_u32(const uint8_t * src) noexcept
{
    return static_cast<uint32_t>(src[0]) |
        (static_cast<uint32_t>(src[1]) << 8) |
        (static_cast<uint32_t>(src[2]) << 16) |
        (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t get_u64(const uint8_t * src) noexcept
{
    uint64_t value = 0;
    for (std::size_t index = 0; index < 8; ++index) {
        value |= static_cast<uint64_t>(src[index]) << (index * 8U);
    }
    return value;
}

}  // namespace

bool is_local_ipv4(uint32_t address_host_order) noexcept
{
    if (address_host_order == 0U || address_host_order == 0xFFFFFFFFU) {
        return false;
    }
    const uint32_t first_octet = (address_host_order >> 24) & 0xFFU;
    if (first_octet == 127U || first_octet == 10U) {
        return true;
    }
    if ((address_host_order & 0xFFF00000U) == 0xAC100000U) {  // 172.16.0.0/12
        return true;
    }
    if ((address_host_order & 0xFFFF0000U) == 0xC0A80000U) {  // 192.168.0.0/16
        return true;
    }
    if ((address_host_order & 0xFFFF0000U) == 0xA9FE0000U) {  // 169.254.0.0/16
        return true;
    }
    return false;
}

uint32_t gamepad_crc32(const uint8_t * data, std::size_t size) noexcept
{
    uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t index = 0; index < size; ++index) {
        crc ^= static_cast<uint32_t>(data[index]);
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

bool encode_gamepad_packet(
    const GamepadPacket & packet,
    std::array<uint8_t, kGamepadFrameSize> & out) noexcept
{
    if (packet.session == 0U || packet.sequence == 0U ||
        packet.state.controller > kGamepadMaxControllerIndex ||
        (packet.state.buttons & static_cast<uint16_t>(~gamepad_button::kKnownMask)) != 0U) {
        return false;
    }
    out.fill(0);
    put_u32(out.data() + kMagicOffset, kGamepadFrameMagic);
    out[kVersionOffset] = kGamepadProtocolVersion;
    out[kFlagsOffset] = packet.state.connected ? kGamepadFlagConnected : 0U;
    out[kControllerOffset] = packet.state.controller;
    out[kReservedOffset] = 0U;
    put_u64(out.data() + kSessionOffset, packet.session);
    put_u64(out.data() + kSequenceOffset, packet.sequence);
    put_u64(out.data() + kDisableSeqOffset, packet.disable_seq);
    put_u16(out.data() + kButtonsOffset, packet.state.buttons);
    out[kLeftTriggerOffset] = packet.state.left_trigger;
    out[kRightTriggerOffset] = packet.state.right_trigger;
    put_u16(out.data() + kLeftXOffset, static_cast<uint16_t>(packet.state.left_stick_x));
    put_u16(out.data() + kLeftYOffset, static_cast<uint16_t>(packet.state.left_stick_y));
    put_u16(out.data() + kRightXOffset, static_cast<uint16_t>(packet.state.right_stick_x));
    put_u16(out.data() + kRightYOffset, static_cast<uint16_t>(packet.state.right_stick_y));
    put_u32(out.data() + kCrcOffset, gamepad_crc32(out.data(), kPayloadSize));
    return true;
}

bool decode_gamepad_packet(
    const uint8_t * data,
    std::size_t size,
    GamepadPacket & out) noexcept
{
    if (data == nullptr || size != kGamepadFrameSize) {
        return false;
    }
    if (get_u32(data + kMagicOffset) != kGamepadFrameMagic ||
        data[kVersionOffset] != kGamepadProtocolVersion ||
        (data[kFlagsOffset] & static_cast<uint8_t>(~kGamepadFlagConnected)) != 0U ||
        data[kControllerOffset] > kGamepadMaxControllerIndex ||
        data[kReservedOffset] != 0U) {
        return false;
    }
    if (get_u32(data + kCrcOffset) != gamepad_crc32(data, kPayloadSize)) {
        return false;
    }

    GamepadPacket decoded;
    decoded.session = get_u64(data + kSessionOffset);
    decoded.sequence = get_u64(data + kSequenceOffset);
    decoded.disable_seq = get_u64(data + kDisableSeqOffset);
    decoded.state.connected = (data[kFlagsOffset] & kGamepadFlagConnected) != 0U;
    decoded.state.controller = data[kControllerOffset];
    decoded.state.buttons = get_u16(data + kButtonsOffset);
    decoded.state.left_trigger = data[kLeftTriggerOffset];
    decoded.state.right_trigger = data[kRightTriggerOffset];
    decoded.state.left_stick_x = static_cast<int16_t>(get_u16(data + kLeftXOffset));
    decoded.state.left_stick_y = static_cast<int16_t>(get_u16(data + kLeftYOffset));
    decoded.state.right_stick_x = static_cast<int16_t>(get_u16(data + kRightXOffset));
    decoded.state.right_stick_y = static_cast<int16_t>(get_u16(data + kRightYOffset));
    if (decoded.session == 0U || decoded.sequence == 0U ||
        (decoded.state.buttons & static_cast<uint16_t>(~gamepad_button::kKnownMask)) != 0U) {
        return false;
    }
    out = decoded;
    return true;
}

GamepadStream::IngestResult GamepadStream::ingest(
    const uint8_t * data,
    std::size_t size,
    int64_t now_ns) noexcept
{
    GamepadPacket decoded;
    if (!decode_gamepad_packet(data, size, decoded)) {
        return IngestResult::kRejected;
    }
    if (!has_session_) {
        has_session_ = true;
        session_ = decoded.session;
        last_sequence_ = decoded.sequence;
        packet_ = decoded;
        has_packet_ = true;
        last_packet_at_ns_ = now_ns;
        return IngestResult::kNewSession;
    }
    if (decoded.session < session_) {
        return IngestResult::kRejected;
    }
    if (decoded.session > session_) {
        session_ = decoded.session;
        last_sequence_ = decoded.sequence;
        packet_ = decoded;
        has_packet_ = true;
        last_packet_at_ns_ = now_ns;
        return IngestResult::kNewSession;
    }
    if (decoded.sequence <= last_sequence_) {
        return IngestResult::kRejected;
    }
    last_sequence_ = decoded.sequence;
    packet_ = decoded;
    has_packet_ = true;
    last_packet_at_ns_ = now_ns;
    return IngestResult::kAccepted;
}

bool GamepadStream::online(int64_t now_ns, int64_t timeout_ns) const noexcept
{
    return has_packet_ && packet_.state.connected && timeout_ns > 0 &&
        now_ns >= last_packet_at_ns_ && now_ns - last_packet_at_ns_ <= timeout_ns;
}

void GamepadStream::reset()
{
    has_session_ = false;
    session_ = 0;
    last_sequence_ = 0;
    has_packet_ = false;
    packet_ = GamepadPacket{};
    last_packet_at_ns_ = 0;
}

}  // namespace engibot_input
