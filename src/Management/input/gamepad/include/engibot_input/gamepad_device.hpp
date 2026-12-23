#ifndef ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_
#define ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>

#include "engibot_input/gamepad_protocol.hpp"
#include "engibot_input/input_device_base.hpp"

namespace engibot_input {

struct GamepadSnapshot {
    bool is_online{false};
    std::uint64_t receiver_session{0};
    GamepadPacket packet{};
};

class GamepadDevice final : public InputDeviceBase<GamepadSnapshot> {
public:
    GamepadDevice(std::chrono::nanoseconds timeout, TimePoint started_at)
        : timeout_ns_(timeout.count())
    {
        const auto start_ns = to_ns(started_at);
        receiver_session_ = start_ns > 0 ? static_cast<std::uint64_t>(start_ns) : 1U;
    }

    bool ingest(const std::uint8_t * data, std::size_t size, TimePoint received_at)
    {
        return stream_.ingest(data, size, to_ns(received_at)) !=
            GamepadStream::IngestResult::kRejected;
    }

    GamepadSnapshot snapshot(TimePoint now) const override
    {
        GamepadSnapshot raw;
        raw.receiver_session = receiver_session_;
        raw.is_online = stream_.online(to_ns(now), timeout_ns_);
        if (stream_.has_packet()) {
            raw.packet = stream_.packet();
            if (!raw.is_online) {
                // Keep sender identity and disable history across stale heartbeats.
                raw.packet.state = GamepadState{};
            }
        }
        return raw;
    }

private:
    std::int64_t timeout_ns_;
    std::uint64_t receiver_session_;
    GamepadStream stream_;
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_
