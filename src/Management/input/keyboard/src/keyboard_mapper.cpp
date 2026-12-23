#include "engibot_input/keyboard_mapper.hpp"

#include <utility>

namespace engibot_input {

KeyboardMapper::KeyboardMapper(const KeyboardMapperConfig & config)
    : config_(config)
{
}

void KeyboardMapper::set_config(const KeyboardMapperConfig & config)
{
    config_ = config;
}

int KeyboardMapper::key_index(char key)
{
    switch (key) {
        case 'w': return kW;
        case 's': return kS;
        case 'a': return kA;
        case 'd': return kD;
        case 'j': return kJ;
        case 'l': return kL;
        case 'i': return kI;
        case 'k': return kK;
        default: return -1;
    }
}

bool KeyboardMapper::handle_key(char key, std::chrono::steady_clock::time_point now)
{
    if (key == 'q') {
        return false;
    }

    bool recognized = false;
    if (key == 'e') {
        enabled_ = true;
        ++enable_seq_;
        recognized = true;
    } else if (key == 'x') {
        enabled_ = false;
        key_times_.fill(std::chrono::steady_clock::time_point{});
        ++disable_seq_;
        recognized = true;
    } else {
        switch (key) {
            case '0':
                sa_ = config_.sa_none;
                recognized = true;
                break;
            case '1':
                sa_ = config_.sa_swerve_gimbal;
                sc_ = config_.sc_manual;
                recognized = true;
                break;
            case '4':
                sa_ = config_.sa_arm;
                sc_ = config_.sc_arm_teleop;
                recognized = true;
                break;
            case '5':
                sa_ = config_.sa_arm;
                sc_ = config_.sc_arm_gravity;
                recognized = true;
                break;
            case '6':
                sa_ = config_.sa_arm;
                sc_ = config_.sc_arm_lock;
                recognized = true;
                break;
            default: {
                const int index = key_index(key);
                if (index >= 0) {
                    key_times_[static_cast<std::size_t>(index)] = now;
                    recognized = true;
                }
                break;
            }
        }
    }
    if (recognized) {
        ++operation_seq_;
    }
    return true;
}

bool KeyboardMapper::held(
    KeyIndex key,
    std::chrono::steady_clock::time_point now) const
{
    const auto pressed_at = key_times_[static_cast<std::size_t>(key)];
    if (pressed_at == std::chrono::steady_clock::time_point{}) {
        return false;
    }
    if (now < pressed_at) {
        return false;
    }
    return now - pressed_at <= std::chrono::milliseconds(config_.key_timeout_ms);
}

KeyboardRawState KeyboardMapper::snapshot(std::chrono::steady_clock::time_point now) const
{
    KeyboardRawState state;
    state.enabled = enabled_;
    state.sa = sa_;
    state.sc = sc_;
    state.operation_seq = operation_seq_;
    state.disable_seq = disable_seq_;
    state.enable_seq = enable_seq_;

    const auto axis = [this, now](KeyIndex positive, KeyIndex negative, int16_t amplitude) {
        const bool pos = held(positive, now);
        const bool neg = held(negative, now);
        if (pos == neg) {
            return static_cast<int16_t>(0);
        }
        return static_cast<int16_t>(pos ? amplitude : -amplitude);
    };

    if (sa_ == config_.sa_arm) {
        // Ref robot_input arm signs are all +1: w/a/i/l are positive axes.
        // The keyboard raw polarity is chosen so the mapped ref command has the
        // same intuitive direction as the chassis mapping.
        state.right_stick_y = axis(kW, kS, config_.arm_amplitude);
        state.right_stick_x = axis(kA, kD, config_.arm_amplitude);
        state.left_stick_x = axis(kL, kJ, config_.arm_amplitude);
        state.left_stick_y = axis(kI, kK, config_.arm_amplitude);
    } else if (sa_ == config_.sa_swerve_gimbal) {
        // Ref robot_input.yaml chassis signs are vx_sign=vy_sign=-1.
        // w/d send positive raw polarity only for keys whose mapped axis is
        // intended positive; gimbal yaw sign is +1.
        state.right_stick_y = axis(kS, kW, config_.chassis_amplitude);
        state.right_stick_x = axis(kD, kA, config_.chassis_amplitude);
        state.left_stick_x = axis(kL, kJ, config_.gimbal_amplitude);
        state.left_stick_y = axis(kI, kK, config_.arm_amplitude);
    } else {
        state.right_stick_y = axis(kS, kW, config_.chassis_amplitude);
        state.right_stick_x = axis(kD, kA, config_.chassis_amplitude);
        state.left_stick_x = axis(kL, kJ, config_.gimbal_amplitude);
        state.left_stick_y = axis(kI, kK, config_.arm_amplitude);
    }
    return state;
}

}  // namespace engibot_input