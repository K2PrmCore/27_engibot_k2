#ifndef ENGIBOT_INPUT__KEYBOARD_DEVICE_HPP_
#define ENGIBOT_INPUT__KEYBOARD_DEVICE_HPP_

#include <chrono>

#include "engibot_input/keyboard_mapper.hpp"

namespace engibot_input {

struct KeyboardSnapshot {
    bool is_online;
    KeyboardRawState state;
};

class KeyboardDevice final {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit KeyboardDevice(const KeyboardMapperConfig & config)
        : mapper_(config)
    {
    }

    bool handle_key(char key, TimePoint received_at)
    {
        return mapper_.handle_key(key, received_at);
    }

    void disconnect()
    {
        is_online_ = false;
    }

    KeyboardSnapshot snapshot(TimePoint now) const
    {
        return {is_online_, mapper_.snapshot(now)};
    }

private:
    KeyboardMapper mapper_;
    bool is_online_{true};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__KEYBOARD_DEVICE_HPP_
