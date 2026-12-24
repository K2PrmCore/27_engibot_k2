#ifndef ENGIBOT_INPUT__ET08_DEVICE_HPP_
#define ENGIBOT_INPUT__ET08_DEVICE_HPP_

#include <chrono>
#include <cstdint>

#include "engibot_input/et08_decoder.hpp"

namespace engibot_input {

struct Et08PublishState {
    Et08Sample sample{};
    std::uint64_t stream_session{0};
    std::uint64_t disable_seq{0};
};

class Et08Device final {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit Et08Device(std::chrono::nanoseconds timeout)
        : Et08Device(timeout, std::chrono::steady_clock::now())
    {
    }

    Et08Device(std::chrono::nanoseconds timeout, TimePoint started_at)
        : timeout_ns_(timeout.count()),
          stream_session_(session_from(to_ns(started_at)))
    {
    }

    void update(const Et08Sample & sample, TimePoint received_at)
    {
        const std::int64_t received_ns = to_ns(received_at);
        if (link_usable_ && !fresh(latest_, received_ns)) {
            disable_link();
        }
        const bool usable = sample.is_online && sample.sd == kSdEnabled;
        if (usable) {
            link_usable_ = true;
        } else {
            disable_link();
        }
        latest_ = TimedSample{sample, received_ns};
    }

    void reset()
    {
        reset(std::chrono::steady_clock::now());
    }

    void reset(TimePoint now)
    {
        disable_link();
        latest_ = TimedSample{};
        link_usable_ = false;
        const std::uint64_t candidate = session_from(to_ns(now));
        const std::uint64_t next = candidate > stream_session_ ?
            candidate : stream_session_ + 1U;
        stream_session_ = next == 0U ? 1U : next;
    }

    Et08Sample snapshot(TimePoint now) const
    {
        if (!latest_.sample.is_online ||
            !Et08Decoder::link_is_fresh(latest_.at_ns, to_ns(now), timeout_ns_)) {
            return {};
        }
        return latest_.sample;
    }

    // Advances publication state: a timeout edge increments disable_seq once;
    // the returned sample is always the latest real sample (or offline), never
    // an older replayed sample.
    Et08PublishState publish_snapshot(TimePoint now)
    {
        const std::int64_t now_ns = to_ns(now);
        if (link_usable_ && !fresh(latest_, now_ns)) {
            disable_link();
        }
        Et08PublishState out;
        out.sample = snapshot(now);
        out.stream_session = stream_session_;
        out.disable_seq = disable_seq_;
        return out;
    }

    std::uint64_t stream_session() const { return stream_session_; }
    std::uint64_t disable_seq() const { return disable_seq_; }

private:
    struct TimedSample {
        Et08Sample sample{};
        std::int64_t at_ns{0};
    };

    static constexpr std::uint8_t kSdEnabled = 1;

    static std::int64_t to_ns(TimePoint time)
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            time.time_since_epoch()).count();
    }

    static std::uint64_t session_from(std::int64_t at_ns)
    {
        return at_ns > 0 ? static_cast<std::uint64_t>(at_ns) : 1U;
    }

    void disable_link()
    {
        if (link_usable_) {
            link_usable_ = false;
            ++disable_seq_;
        }
    }

    bool fresh(const TimedSample & timed, std::int64_t now_ns) const
    {
        return timed.sample.is_online &&
            Et08Decoder::link_is_fresh(timed.at_ns, now_ns, timeout_ns_);
    }

    std::int64_t timeout_ns_;
    std::uint64_t stream_session_{1};
    std::uint64_t disable_seq_{0};
    TimedSample latest_{};
    bool link_usable_{false};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__ET08_DEVICE_HPP_
