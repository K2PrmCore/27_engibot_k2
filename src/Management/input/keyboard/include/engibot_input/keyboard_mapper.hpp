#ifndef ENGIBOT_INPUT__KEYBOARD_MAPPER_HPP_
#define ENGIBOT_INPUT__KEYBOARD_MAPPER_HPP_

#include <array>
#include <chrono>
#include <cstdint>

namespace engibot_input {

struct KeyboardRawState {
    bool enabled{false};
    uint8_t sa{1};
    uint8_t sc{1};
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    uint64_t operation_seq{0};
    uint64_t disable_seq{0};
    uint64_t enable_seq{0};
};

struct KeyboardMapperConfig {
    int16_t chassis_amplitude{160};
    int16_t gimbal_amplitude{280};
    int16_t arm_amplitude{160};
    int key_timeout_ms{100};
    uint8_t sa_arm{1};
    uint8_t sa_swerve_gimbal{2};
    uint8_t sa_none{3};
    uint8_t sc_manual{2};
    uint8_t sc_arm_teleop{1};
    uint8_t sc_arm_gravity{2};
    uint8_t sc_arm_lock{3};
};

// Pure keyboard state machine used by the TTY node and unit checks.
// Keys:
//   e enable, x disable/release/clear motion, q quit
//   0 none; 1 chassis MANUAL
//   4 arm TELEOP; 5 arm GRAVITY; 6 arm LOCK
//   w/s right_stick_y, a/d right_stick_x, j/l left_stick_x, i/k left_stick_y
class KeyboardMapper {
public:
    explicit KeyboardMapper(const KeyboardMapperConfig & config = KeyboardMapperConfig{});

    void set_config(const KeyboardMapperConfig & config);
    bool handle_key(char key, std::chrono::steady_clock::time_point now);
    KeyboardRawState snapshot(std::chrono::steady_clock::time_point now) const;

private:
    enum KeyIndex {
        kW = 0,
        kS,
        kA,
        kD,
        kJ,
        kL,
        kI,
        kK,
        kKeyCount,
    };

    static int key_index(char key);
    bool held(KeyIndex key, std::chrono::steady_clock::time_point now) const;

    KeyboardMapperConfig config_;
    bool enabled_{false};
    uint8_t sa_{1};
    uint8_t sc_{1};
    std::array<std::chrono::steady_clock::time_point, kKeyCount> key_times_{};
    uint64_t operation_seq_{0};
    uint64_t disable_seq_{0};
    uint64_t enable_seq_{0};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__KEYBOARD_MAPPER_HPP_