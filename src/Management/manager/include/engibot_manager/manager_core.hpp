#ifndef ENGIBOT_MANAGER__MANAGER_CORE_HPP_
#define ENGIBOT_MANAGER__MANAGER_CORE_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "input_interface/command_constants.hpp"

namespace engibot_manager {

using TimePoint = std::chrono::steady_clock::time_point;

// Legacy alias kept for existing references; operator_command uses the same
// exact integer limit from command_constants.hpp.
inline constexpr uint64_t kMaxChannelEpoch =
    input_interface::command_constants::kMaxExactInteger;
inline constexpr const char * kSourceGamepad = "gamepad";
inline constexpr const char * kSourceEt08 = "et08";
// Retained for the temporarily disconnected keyboard source path.
inline constexpr const char * kSourceKeyboard = "keyboard";

// OperatorCommand.arm_mode operator-intent codes. Upper arm
// controllers map arm_manual_control plus arm_mode to the shared arm chain
// execution_mode constants; these are operator intents, not execution modes.
using input_interface::command_constants::kArmLock;
using input_interface::command_constants::kArmGravity;
using input_interface::command_constants::kArmTeleop;

// XInput XINPUT_GAMEPAD_BUTTONS bit masks (match GamepadInput.msg).
inline constexpr uint16_t kGamepadDpadUp = 1U << 0;
inline constexpr uint16_t kGamepadDpadDown = 1U << 1;
inline constexpr uint16_t kGamepadDpadLeft = 1U << 2;
inline constexpr uint16_t kGamepadDpadRight = 1U << 3;
inline constexpr uint16_t kGamepadLeftThumb = 1U << 6;
inline constexpr uint16_t kGamepadRightThumb = 1U << 7;
inline constexpr uint16_t kGamepadLeftShoulder = 1U << 8;
inline constexpr uint16_t kGamepadRightShoulder = 1U << 9;
inline constexpr uint16_t kGamepadA = 1U << 12;
inline constexpr uint16_t kGamepadB = 1U << 13;
inline constexpr uint16_t kGamepadX = 1U << 14;
inline constexpr uint16_t kGamepadY = 1U << 15;

// ET08 defaults copied from 27_engibot_ref/ros2_ws/src/robot_input/config/robot_input.yaml.
struct MappingConfig {
    // Raw ET08 stick count range. The legacy field name is part of the config API.
    int rocker_range{671};
    double deadband{0.06};

    double chassis_max_vx{3.0};
    double chassis_max_wz{2.0};
    double chassis_max_vy{3.0};
    double chassis_vx_sign{-1.0};
    double chassis_vy_sign{-1.0};

    double gimbal_max_yaw_rate{2.0};
    double gimbal_max_pitch_rate{1.0};
    double gimbal_yaw_sign{1.0};
    double gimbal_pitch_sign{1.0};

    double arm_max_vx{0.2};
    double arm_max_vy{0.2};
    double arm_max_vz{0.2};
    double arm_max_wx{0.5};
    double arm_max_wy{0.5};
    double arm_max_wz{0.5};
    double arm_vx_sign{1.0};
    double arm_vy_sign{1.0};
    double arm_vz_sign{1.0};
    // base_link right-hand rule: +X roll, +Y pitches the tip down, +Z yaw left.
    // D-pad up is tip-up pitch, so its default sign about +Y is negative.
    double arm_wx_sign{1.0};
    double arm_wy_sign{-1.0};
    double arm_wz_sign{1.0};

    uint8_t sd_enable{1};
    uint8_t sd_disable{2};
    uint8_t sa_arm{1};
    uint8_t sa_swerve_gimbal{2};
    uint8_t sa_none{3};
    uint8_t sc_arm_teleop{1};
    uint8_t sc_arm_gravity{2};
    uint8_t sc_arm_lock{3};
};

// Same-machine monotonic microsecond clock + last+1 floor for one nonzero,
// exact (<= 2^53-1) channel generation. Assumes Linux CLOCK_MONOTONIC
// (std::chrono::steady_clock) is nonzero, never goes backwards and keeps
// increasing across process restarts; it resets on reboot, so uniqueness
// across a reboot is not guaranteed. Overflow fails closed and stays failed.
class EpochAllocator {
public:
    uint64_t allocate(TimePoint now);

private:
    uint64_t last_epoch_{0};
};

struct Et08Raw {
    bool online{false};
    uint64_t receiver_session{0};
    uint64_t disable_seq{0};
    // Raw ET08 stick counts; Manager normalizes them with deadband rescale.
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    uint8_t sa{0};
    uint8_t sb{0};
    uint8_t sc{0};
    uint8_t sd{0};
};

struct KeyboardRaw {
    bool online{false};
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

struct GamepadRaw {
    bool online{false};
    uint64_t receiver_session{0};
    uint64_t session{0};
    uint64_t sequence{0};
    uint64_t disable_seq{0};
    uint16_t buttons{0};
    uint8_t left_trigger{0};
    uint8_t right_trigger{0};
    int16_t left_stick_x{0};
    int16_t left_stick_y{0};
    int16_t right_stick_x{0};
    int16_t right_stick_y{0};
};

struct OperatorOutput {
    std::string source;
    bool swerve_manual_control{false};
    bool gimbal_manual_control{false};
    bool arm_manual_control{false};
    // Independent Gantry manual selection flag. ET08 SA=1 SC=3 selects it
    // only while authorized and after the handover centering condition is
    // satisfied; Gamepad and Keyboard never bind it. Arm and Gantry manual
    // control are mutually exclusive and a conflicting selection is rejected.
    bool gantry_manual_control{false};
    uint8_t arm_mode{kArmLock};
    double chassis_vx{0.0};
    double chassis_vy{0.0};
    double chassis_wz{0.0};
    double arm_vx{0.0};
    double arm_vy{0.0};
    double arm_vz{0.0};
    double arm_wx{0.0};
    double arm_wy{0.0};
    double arm_wz{0.0};
    double gimbal_yaw_rate{0.0};
    // Dimensionless ET08 right-stick ratios in [-1, 1]: right_stick.y -> X,
    // right_stick.x -> Y, positive sign like the arm mapping. No physical
    // velocity limit is applied here; the upper Gantry controller scales them.
    double gantry_vx_ratio{0.0};
    double gantry_vy_ratio{0.0};
    uint64_t sequence{0};
    uint64_t swerve_epoch{0};
    uint64_t gimbal_epoch{0};
    uint64_t arm_epoch{0};
    uint64_t gantry_epoch{0};
};

class ManagerCore {
public:
    explicit ManagerCore(
        const MappingConfig & mapping = MappingConfig{},
        double idle_timeout_s = 0.5);

    static bool is_valid_priority(const std::vector<std::string> & priority);

    bool set_priority(const std::vector<std::string> & priority);
    void set_source_timeout(std::chrono::milliseconds timeout) { source_timeout_ = timeout; }
    bool set_idle_timeout(double seconds);
    const std::vector<std::string> & priority() const { return priority_; }
    double idle_timeout_s() const { return idle_timeout_s_; }

    void receive_et08(const Et08Raw & raw, TimePoint received_at);
    void receive_keyboard(const KeyboardRaw & raw, TimePoint received_at);
    void receive_gamepad(const GamepadRaw & raw, TimePoint received_at);

    // Runs 50 Hz-style arbitration at steady time now and returns the unique
    // snapshot shared by /robot/command and /robot/enable for this tick.
    OperatorOutput update(TimePoint now, bool joint_follow = false);

    const std::string & active_source() const { return selected_source_; }
    bool source_armed(const std::string & source) const;

private:
    static constexpr std::size_t kSwerveChannel = 0;
    static constexpr std::size_t kGimbalChannel = 1;
    static constexpr std::size_t kArmChannel = 2;
    static constexpr std::size_t kGantryChannel = 3;
    static constexpr std::size_t kChannelCount = 4;

    struct ChannelEpochState {
        uint64_t epoch{0};
        bool selected{false};
        uint64_t seen_selection_revision{0};
    };

    struct SourceSlot {
        bool has_sample{false};
        bool online_flag{false};
        TimePoint received_at{};
        Et08Raw et08{};
        KeyboardRaw keyboard{};
        GamepadRaw gamepad{};
        bool prev_valid{false};
        uint8_t prev_sa{0};
        uint8_t prev_sc{0};
        uint8_t prev_sd{0};
        // Last usable ET08 selection mode (0 other, 1 arm, 2 gantry) and the
        // handover wait latched until a neutral frame is observed in the
        // current arm/gantry mode.
        uint8_t prev_et08_mode{0};
        bool et08_handover_pending{false};
        uint64_t seen_operation_seq{0};
        uint64_t seen_disable_seq{0};
        uint64_t seen_enable_seq{0};
        uint64_t seen_receiver_session{0};
        uint64_t seen_gamepad_session{0};
        uint64_t seen_gamepad_sequence{0};
        uint16_t prev_buttons{0};
        bool has_operation{false};
        TimePoint last_operation{};
        std::array<bool, kChannelCount> selection{};
        std::array<uint64_t, kChannelCount> selection_revision{};

        bool armed{false};
        bool released{false};
        bool enable_requested{false};
        bool fresh_enable{false};
        bool disable_event_pending{false};
        TimePoint requested_at{};
        TimePoint released_at{};
    };

    SourceSlot & slot_for(const std::string & source);
    const SourceSlot & slot_for(const std::string & source) const;
    static void reset_authorization(SourceSlot & slot);
    void reset_all_authorizations();
    void reset_other_authorizations(const SourceSlot & active);
    void expire_stale_sources(TimePoint now);
    void authorize_keyboard(SourceSlot & active, bool & force_neutral);
    void authorize_et08(
        SourceSlot & active, bool neutral, bool & force_neutral);
    void authorize_gamepad(SourceSlot & active, bool & force_neutral);
    bool slot_online(const SourceSlot & slot, TimePoint now) const;
    bool is_idle(const SourceSlot & slot, TimePoint now) const;
    void note_selection(
        SourceSlot & slot, bool swerve, bool gimbal, bool arm, bool gantry) const;
    void note_source_selection(
        SourceSlot & slot, bool usable, uint8_t sa, uint8_t sc) const;
    void reset_channel_epochs();
    bool update_channel_epochs(
        const SourceSlot & active, OperatorOutput & output, TimePoint now);
    std::string choose_source(TimePoint now, bool joint_follow) const;
    OperatorOutput map_source(
        const std::string & source,
        const SourceSlot & slot,
        const MappingConfig & config,
        bool zero_motion,
        bool & globally_enabled) const;
    OperatorOutput map_gamepad(
        const GamepadRaw & raw,
        const MappingConfig & config,
        bool zero_motion,
        bool & globally_enabled) const;

    MappingConfig config_;
    std::chrono::milliseconds source_timeout_{200};
    double idle_timeout_s_{0.5};
    std::vector<std::string> priority_{kSourceGamepad, kSourceEt08};
    SourceSlot et08_;
    SourceSlot keyboard_;
    SourceSlot gamepad_;
    std::string selected_source_;
    uint64_t sequence_{0};
    EpochAllocator epoch_allocator_;
    std::array<ChannelEpochState, kChannelCount> channel_epochs_{};
    bool global_authorized_{false};
};

}  // namespace engibot_manager

#endif  // ENGIBOT_MANAGER__MANAGER_CORE_HPP_
