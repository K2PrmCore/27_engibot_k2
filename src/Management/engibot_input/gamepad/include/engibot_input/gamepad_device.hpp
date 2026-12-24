#ifndef ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_
#define ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>

#include "engibot_input/gamepad_protocol.hpp"

namespace engibot_input {

struct GamepadSnapshot {
    bool is_online{false};
    std::uint64_t stream_session{0};
    GamepadPacket packet{};
};

class GamepadDevice final {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    GamepadDevice(std::chrono::nanoseconds timeout, TimePoint started_at)
        : timeout_ns_(timeout.count())
    {
        const auto start_ns = to_ns(started_at);
        stream_session_ = start_ns > 0 ? static_cast<std::uint64_t>(start_ns) : 1U;
    }

    bool ingest(const std::uint8_t * data, std::size_t size, TimePoint received_at)
    {
        const auto result = stream_.ingest(data, size, to_ns(received_at));
        if (result == GamepadStream::IngestResult::kRejected) {
            return false;
        }
        if (result == GamepadStream::IngestResult::kNewSession) {
            std::uint64_t candidate = static_cast<std::uint64_t>(to_ns(received_at));
            if (candidate <= stream_session_) {
                candidate = stream_session_ + 1U;
            }
            stream_session_ = candidate == 0U ? 1U : candidate;
        }
        return true;
    }

    GamepadSnapshot snapshot(TimePoint now) const
    {
        GamepadSnapshot raw;
        raw.stream_session = stream_session_;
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
    static std::int64_t to_ns(TimePoint time)
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            time.time_since_epoch()).count();
    }

    std::int64_t timeout_ns_;
    std::uint64_t stream_session_;
    GamepadStream stream_;
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__GAMEPAD_DEVICE_HPP_
