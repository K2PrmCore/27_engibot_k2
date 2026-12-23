#ifndef ENGIBOT_INPUT__INPUT_DEVICE_BASE_HPP_
#define ENGIBOT_INPUT__INPUT_DEVICE_BASE_HPP_

#include <chrono>
#include <cstdint>

namespace engibot_input {

template<class Raw>
class InputDeviceBase {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    virtual ~InputDeviceBase() = default;

    // Read without consuming events or refreshing the last input time.
    // The caller serializes updates and snapshots.
    virtual Raw snapshot(TimePoint now) const = 0;

protected:
    static std::int64_t to_ns(TimePoint time)
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            time.time_since_epoch()).count();
    }
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__INPUT_DEVICE_BASE_HPP_
