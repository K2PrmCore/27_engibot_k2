#include "engibot_manager/manager_core.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>

namespace engibot_manager {

namespace {

constexpr double kGamepadAxisFullScale = 32767.0;
constexpr double kGamepadTriggerFullScale = 255.0;
constexpr uint8_t kEt08ModeOther = 0;
constexpr uint8_t kEt08ModeArm = 1;
constexpr uint8_t kEt08ModeGantry = 2;

double normalize_stick(int16_t raw, double deadband_ratio, int stick_range)
{
    if (stick_range <= 0) {
        return 0.0;
    }
    const double range = static_cast<double>(stick_range);
    const double deadband = std::clamp(deadband_ratio, 0.0, 0.99) * range;
    const double effective_range = range - deadband;
    if (effective_range <= 0.0) {
        return 0.0;
    }
    const double value = static_cast<double>(raw);
    if (std::abs(value) <= deadband) {
        return 0.0;
    }
    if (value > 0.0) {
        return std::clamp((value - deadband) / effective_range, 0.0, 1.0);
    }
    return std::clamp((value + deadband) / effective_range, -1.0, 0.0);
}

bool stick_active(int16_t raw, const MappingConfig & config)
{
    return std::abs(static_cast<double>(raw)) >
        config.deadband * static_cast<double>(config.rocker_range);
}

template<class Raw>
bool sticks_neutral(const Raw & raw, const MappingConfig & config)
{
    return !stick_active(raw.right_stick_x, config) &&
        !stick_active(raw.right_stick_y, config) &&
        !stick_active(raw.left_stick_x, config) &&
        !stick_active(raw.left_stick_y, config);
}

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

Vec2 normalize_et08_stick(
    int16_t raw_x,
    int16_t raw_y,
    const MappingConfig & config,
    bool zero_motion)
{
    if (zero_motion) {
        return Vec2{0.0, 0.0};
    }
    return Vec2{
        normalize_stick(raw_x, config.deadband, config.rocker_range),
        normalize_stick(raw_y, config.deadband, config.rocker_range)};
}

double normalize_gamepad_axis(int16_t raw)
{
    return std::clamp(
        static_cast<double>(raw) / kGamepadAxisFullScale, -1.0, 1.0);
}

// Radial deadzone with one linear rescale; output 2D magnitude never exceeds 1.
Vec2 normalize_gamepad_stick(int16_t raw_x, int16_t raw_y, double deadband_ratio)
{
    const double x = normalize_gamepad_axis(raw_x);
    const double y = normalize_gamepad_axis(raw_y);
    const double magnitude = std::hypot(x, y);
    const double deadband = std::clamp(deadband_ratio, 0.0, 0.99);
    if (magnitude <= deadband || magnitude <= 0.0) {
        return Vec2{0.0, 0.0};
    }
    const double scaled = std::min(1.0, (magnitude - deadband) / (1.0 - deadband));
    return Vec2{x / magnitude * scaled, y / magnitude * scaled};
}

double normalize_gamepad_trigger(uint8_t raw)
{
    return std::clamp(
        static_cast<double>(raw) / kGamepadTriggerFullScale, 0.0, 1.0);
}

double button_value(uint16_t buttons, uint16_t mask)
{
    return (buttons & mask) != 0U ? 1.0 : 0.0;
}

bool gamepad_neutral(const GamepadRaw & raw, const MappingConfig & config)
{
    const Vec2 left = normalize_gamepad_stick(
        raw.left_stick_x, raw.left_stick_y, config.deadband);
    const Vec2 right = normalize_gamepad_stick(
        raw.right_stick_x, raw.right_stick_y, config.deadband);
    if (left.x != 0.0 || left.y != 0.0 || right.x != 0.0 || right.y != 0.0) {
        return false;
    }
    if (raw.left_trigger != 0U || raw.right_trigger != 0U) {
        return false;
    }
    const uint16_t blocking_buttons = kGamepadLeftThumb | kGamepadRightThumb |
        kGamepadDpadUp | kGamepadDpadDown |
        kGamepadDpadLeft | kGamepadDpadRight | kGamepadLeftShoulder |
        kGamepadRightShoulder | kGamepadX | kGamepadY | kGamepadB;
    return (raw.buttons & blocking_buttons) == 0U;
}

bool gamepad_control_active(const GamepadRaw & raw, const MappingConfig & config)
{
    const Vec2 left = normalize_gamepad_stick(
        raw.left_stick_x, raw.left_stick_y, config.deadband);
    const Vec2 right = normalize_gamepad_stick(
        raw.right_stick_x, raw.right_stick_y, config.deadband);
    return left.x != 0.0 || left.y != 0.0 || right.x != 0.0 || right.y != 0.0 ||
        raw.left_trigger != 0U || raw.right_trigger != 0U ||
        raw.buttons != 0U;
}

OperatorOutput neutral_output(const std::string & source)
{
    OperatorOutput out;
    out.source = source;
    return out;
}

}  // namespace

uint64_t EpochAllocator::allocate(TimePoint now)
{
    if (last_epoch_ >= kMaxChannelEpoch) {
        return 0;
    }
    const auto steady_us = std::chrono::duration_cast<std::chrono::microseconds>(
        now.time_since_epoch()).count();
    uint64_t candidate = steady_us > 0 ? static_cast<uint64_t>(steady_us) : 0ULL;
    if (candidate <= last_epoch_) {
        candidate = last_epoch_ + 1;
    }
    if (candidate == 0) {
        candidate = 1;
    }
    if (candidate > kMaxChannelEpoch) {
        last_epoch_ = kMaxChannelEpoch;
        return 0;
    }
    last_epoch_ = candidate;
    return candidate;
}

ManagerCore::ManagerCore(const MappingConfig & mapping, double idle_timeout_s)
    : config_(mapping), idle_timeout_s_(idle_timeout_s >= 0.0 ? idle_timeout_s : 0.5)
{
}

bool ManagerCore::is_valid_priority(const std::vector<std::string> & priority)
{
    std::set<std::string> seen;
    for (const auto & source : priority) {
        if (source != kSourceGamepad && source != kSourceEt08) {
            return false;
        }
        if (!seen.insert(source).second) {
            return false;
        }
    }
    return true;
}

bool ManagerCore::set_priority(const std::vector<std::string> & priority)
{
    if (!is_valid_priority(priority)) {
        return false;
    }
    priority_ = priority;
    return true;
}

bool ManagerCore::set_idle_timeout(double seconds)
{
    if (!std::isfinite(seconds) || seconds < 0.0) {
        return false;
    }
    idle_timeout_s_ = seconds;
    return true;
}

ManagerCore::SourceSlot & ManagerCore::slot_for(const std::string & source)
{
    if (source == kSourceGamepad) {
        return gamepad_;
    }
    if (source == kSourceEt08) {
        return et08_;
    }
    return keyboard_;
}

const ManagerCore::SourceSlot & ManagerCore::slot_for(const std::string & source) const
{
    if (source == kSourceGamepad) {
        return gamepad_;
    }
    if (source == kSourceEt08) {
        return et08_;
    }
    return keyboard_;
}

void ManagerCore::reset_authorization(SourceSlot & slot)
{
    slot.armed = false;
    slot.released = false;
    slot.enable_requested = false;
    slot.fresh_enable = false;
    slot.disable_event_pending = false;
    slot.requested_at = TimePoint{};
    slot.released_at = TimePoint{};
    slot.prev_et08_mode = kEt08ModeOther;
    slot.et08_handover_pending = false;
}

void ManagerCore::reset_all_authorizations()
{
    for (SourceSlot * slot : {&et08_, &keyboard_, &gamepad_}) {
        reset_authorization(*slot);
    }
}

void ManagerCore::reset_other_authorizations(const SourceSlot & active)
{
    for (SourceSlot * slot : {&et08_, &keyboard_, &gamepad_}) {
        if (slot != &active) {
            reset_authorization(*slot);
        }
    }
}

void ManagerCore::expire_stale_sources(TimePoint now)
{
    for (SourceSlot * slot : {&et08_, &keyboard_, &gamepad_}) {
        if (!slot_online(*slot, now)) {
            if (slot->armed || slot->prev_valid || slot->has_operation ||
                slot->released || slot->enable_requested ||
                slot->disable_event_pending || slot->fresh_enable) {
                slot->armed = false;
                slot->prev_valid = false;
                slot->has_operation = false;
                reset_authorization(*slot);
            }
        }
    }
}

bool ManagerCore::source_armed(const std::string & source) const
{
    if (source != kSourceGamepad && source != kSourceEt08) {
        return false;
    }
    return slot_for(source).armed;
}

bool ManagerCore::slot_online(const SourceSlot & slot, TimePoint now) const
{
    return slot.has_sample && slot.online_flag && now >= slot.received_at &&
        now - slot.received_at <= source_timeout_;
}

bool ManagerCore::is_idle(const SourceSlot & slot, TimePoint now) const
{
    if (!slot.has_operation) {
        return true;
    }
    if (now < slot.last_operation) {
        return false;
    }
    const double age_s = std::chrono::duration<double>(now - slot.last_operation).count();
    return age_s > idle_timeout_s_;
}

void ManagerCore::note_selection(
    SourceSlot & slot, bool swerve, bool gimbal, bool arm, bool gantry) const
{
    const bool selected[kChannelCount] = {swerve, gimbal, arm, gantry};
    for (std::size_t index = 0; index < kChannelCount; ++index) {
        if (slot.selection[index] != selected[index]) {
            slot.selection[index] = selected[index];
            ++slot.selection_revision[index];
        }
    }
}

void ManagerCore::note_source_selection(
    SourceSlot & slot, bool usable, uint8_t sa, uint8_t sc) const
{
    const bool swerve_gimbal = usable && sa == config_.sa_swerve_gimbal &&
        sc >= 1 && sc <= 3;
    const bool arm = usable && sa == config_.sa_arm;
    // Only explicit SC=3 under SA=1 selects gantry; SA=3 and invalid SC do not.
    const bool gantry = usable && sa == config_.sa_arm && sc == config_.sc_arm_lock;
    note_selection(slot, swerve_gimbal, swerve_gimbal, arm, gantry);
}

void ManagerCore::reset_channel_epochs()
{
    for (auto & state : channel_epochs_) {
        state = ChannelEpochState{};
    }
    global_authorized_ = false;
}

bool ManagerCore::update_channel_epochs(
    const SourceSlot & active, OperatorOutput & output, TimePoint now)
{
    if (!global_authorized_) {
        reset_channel_epochs();
        global_authorized_ = true;
    }

    const auto update_selected = [&](
        std::size_t index, bool selected, uint64_t & epoch_out) -> bool {
        ChannelEpochState & state = channel_epochs_[index];
        const uint64_t revision = active.selection_revision[index];
        if (!selected) {
            state.epoch = 0;
            state.selected = false;
            state.seen_selection_revision = revision;
            epoch_out = 0;
            return true;
        }
        if (state.epoch == 0 || revision != state.seen_selection_revision) {
            const uint64_t allocated = epoch_allocator_.allocate(now);
            if (allocated == 0) {
                return false;
            }
            state.epoch = allocated;
        }
        state.selected = true;
        state.seen_selection_revision = revision;
        epoch_out = state.epoch;
        return true;
    };

    // Arm and gantry are independent modules with mutually exclusive manual
    // control. A conflicting request rejects both conflicting manual selections
    // and zeroes their motion while keeping the arm idle-lock epoch unchanged.
    if (output.arm_manual_control && output.gantry_manual_control) {
        output.arm_manual_control = false;
        output.gantry_manual_control = false;
        output.arm_mode = kArmLock;
        output.arm_vx = 0.0;
        output.arm_vy = 0.0;
        output.arm_vz = 0.0;
        output.arm_wx = 0.0;
        output.arm_wy = 0.0;
        output.arm_wz = 0.0;
        output.gantry_vx_ratio = 0.0;
        output.gantry_vy_ratio = 0.0;
    }
    if (!update_selected(
            kSwerveChannel, output.swerve_manual_control, output.swerve_epoch)) {
        return false;
    }

    // 首次选中才授权云台，同一全局授权内交出手动权只锁姿。
    auto & gimbal = channel_epochs_[kGimbalChannel];
    if (gimbal.epoch == 0 && output.gimbal_manual_control) {
        gimbal.epoch = epoch_allocator_.allocate(now);
        if (gimbal.epoch == 0) {
            return false;
        }
    }
    output.gimbal_epoch = gimbal.epoch;

    // Gantry starts at 0 after a global authorization reset and allocates its
    // own generation only on an explicit centered selection. Once allocated it
    // stays nonzero for the rest of this global authorization (manual exit,
    // re-entry and SA=2 keep it as the Lock generation); only fail-closed
    // revocation resets it through reset_channel_epochs().
    ChannelEpochState & gantry = channel_epochs_[kGantryChannel];
    const uint64_t gantry_revision = active.selection_revision[kGantryChannel];
    if (gantry.epoch == 0 && output.gantry_manual_control) {
        const uint64_t allocated = epoch_allocator_.allocate(now);
        if (allocated == 0) {
            return false;
        }
        gantry.epoch = allocated;
    }
    gantry.selected = output.gantry_manual_control;
    gantry.seen_selection_revision = gantry_revision;
    output.gantry_epoch = gantry.epoch;

    // The arm always has a nonzero channel epoch under global authorization,
    // even while not manually selected, so the upper arm controller can send
    // an idle lock reference. Selection is tracked for the whole SA=1 group
    // (including waiting for centering and SC=3), so 1/2 <-> 3 and gantry
    // handover keep the same arm epoch; leaving SA=1 and returning allocates a
    // new one as before.
    ChannelEpochState & arm = channel_epochs_[kArmChannel];
    const uint64_t arm_revision = active.selection_revision[kArmChannel];
    const bool arm_selected = active.selection[kArmChannel];
    const bool reentered_arm = arm_selected &&
        (!arm.selected || arm_revision != arm.seen_selection_revision);
    if (arm.epoch == 0 || reentered_arm) {
        const uint64_t allocated = epoch_allocator_.allocate(now);
        if (allocated == 0) {
            return false;
        }
        arm.epoch = allocated;
    }
    arm.selected = arm_selected;
    arm.seen_selection_revision = arm_revision;
    output.arm_epoch = arm.epoch;
    return true;
}

void ManagerCore::receive_et08(const Et08Raw & raw, TimePoint received_at)
{
    SourceSlot & slot = et08_;
    if (raw.receiver_session == 0) {
        slot.has_sample = true;
        slot.online_flag = false;
        slot.received_at = received_at;
        slot.et08 = raw;
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        note_selection(slot, false, false, false, false);
        return;
    }
    const bool had_sample = slot.has_sample;
    const bool was_online = slot.has_sample && slot.online_flag;
    if (had_sample && raw.receiver_session < slot.seen_receiver_session) {
        // Late frame from an older ET08 stream: ignore completely.
        return;
    }
    const bool stream_changed = had_sample &&
        raw.receiver_session != slot.seen_receiver_session;
    const bool timeout_gap = had_sample && was_online &&
        received_at >= slot.received_at &&
        received_at - slot.received_at > source_timeout_;
    const bool gap = !had_sample || !was_online || stream_changed || timeout_gap;
    if (stream_changed || !had_sample) {
        slot.seen_receiver_session = raw.receiver_session;
    }
    if (gap) {
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        slot.seen_disable_seq = raw.disable_seq;
    }

    slot.has_sample = true;
    slot.online_flag = raw.online;
    slot.received_at = received_at;
    slot.et08 = raw;
    note_source_selection(
        slot, raw.online && raw.sd == config_.sd_enable, raw.sa, raw.sc);

    if (!raw.online) {
        if (raw.disable_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disable_seq;
        }
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        return;
    }

    const bool disabled = raw.sd == config_.sd_disable;
    const bool enabled = raw.sd == config_.sd_enable;
    const bool invalid_switch = !disabled && !enabled;
    const bool neutral = sticks_neutral(raw, config_);
    const bool stick = !neutral;
    const bool mode_edge = !gap && slot.prev_valid &&
        (raw.sa != slot.prev_sa || raw.sc != slot.prev_sc || raw.sd != slot.prev_sd);
    bool disable_event = false;
    if (!gap && raw.disable_seq != slot.seen_disable_seq) {
        disable_event = true;
        if (raw.disable_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disable_seq;
        }
    }
    // Observe arm/gantry selection changes on every received frame, including
    // intermediate positions passed between two Manager updates. A handover
    // involving gantry waits for a neutral frame in the current arm/gantry mode;
    // SA=2 and gamepad keep their original behavior.
    if (enabled && !disable_event) {
        const uint8_t mode = raw.sa == config_.sa_arm ?
            (raw.sc == config_.sc_arm_lock ? kEt08ModeGantry : kEt08ModeArm) :
            kEt08ModeOther;
        if (mode != kEt08ModeOther) {
            const bool handover_from_gantry =
                mode == kEt08ModeGantry || slot.prev_et08_mode == kEt08ModeGantry;
            if (!neutral && mode != slot.prev_et08_mode && handover_from_gantry) {
                slot.et08_handover_pending = true;
            }
            if (neutral) {
                slot.et08_handover_pending = false;
            }
        } else if (slot.prev_et08_mode == kEt08ModeGantry && !neutral) {
            slot.et08_handover_pending = true;
        }
        slot.prev_et08_mode = mode;
    } else {
        slot.et08_handover_pending = false;
        slot.prev_et08_mode = kEt08ModeOther;
    }
    if (stick || mode_edge || (disable_event && selected_source_ == kSourceEt08)) {
        slot.has_operation = true;
        slot.last_operation = received_at;
    }

    // 未选中的遥控器也要观察回中释放，再接受一次新的 SD 使能边沿。
    if (disable_event || invalid_switch) {
        reset_authorization(slot);
        slot.disable_event_pending = true;
    } else if (disabled) {
        slot.armed = false;
        slot.enable_requested = false;
        slot.fresh_enable = false;
        slot.released = neutral;
        slot.released_at = received_at;
    } else if (!slot.armed) {
        if (neutral && slot.released && received_at > slot.released_at &&
            !slot.disable_event_pending) {
            slot.enable_requested = true;
            slot.fresh_enable = true;
            slot.requested_at = received_at;
        }
        slot.released = false;
        if (!neutral) {
            slot.enable_requested = false;
            slot.fresh_enable = false;
        }
    }

    slot.prev_valid = true;
    slot.prev_sa = raw.sa;
    slot.prev_sc = raw.sc;
    slot.prev_sd = raw.sd;
}

void ManagerCore::receive_keyboard(const KeyboardRaw & raw, TimePoint received_at)
{
    // Temporarily disconnected from launch, manager subscription, priority and
    // choose_source fallback; kept intact for later restoration.
    SourceSlot & slot = keyboard_;
    const bool had_sample = slot.has_sample;
    const bool was_online = slot.has_sample && slot.online_flag;
    const bool sequence_regressed = had_sample &&
        (raw.operation_seq < slot.seen_operation_seq ||
        raw.disable_seq < slot.seen_disable_seq ||
        raw.enable_seq < slot.seen_enable_seq);
    const bool timeout_gap = had_sample && was_online && !sequence_regressed &&
        received_at >= slot.received_at &&
        received_at - slot.received_at > source_timeout_;
    const bool baseline = !had_sample || !was_online || sequence_regressed;
    const bool gap = baseline || timeout_gap;
    bool operation_event = false;
    bool disable_event = false;
    bool enable_event = false;
    if (!baseline) {
        operation_event = raw.operation_seq > slot.seen_operation_seq ||
            raw.disable_seq > slot.seen_disable_seq ||
            raw.enable_seq > slot.seen_enable_seq;
        disable_event = raw.disable_seq > slot.seen_disable_seq;
        enable_event = raw.enable_seq > slot.seen_enable_seq;
    }
    slot.seen_operation_seq = raw.operation_seq;
    slot.seen_disable_seq = raw.disable_seq;
    slot.seen_enable_seq = raw.enable_seq;

    if (gap) {
        const bool had_previous = had_sample;
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        if (had_previous) {
            slot.disable_event_pending = true;
        }
    }

    slot.has_sample = true;
    slot.online_flag = raw.online;
    slot.received_at = received_at;
    slot.keyboard = raw;
    note_source_selection(slot, raw.online && raw.enabled, raw.sa, raw.sc);

    if (!raw.online) {
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        return;
    }

    const bool neutral = sticks_neutral(raw, config_);
    if (operation_event || disable_event || enable_event) {
        slot.has_operation = true;
        slot.last_operation = received_at;
    }

    if (disable_event) {
        slot.disable_event_pending = true;
        slot.armed = false;
        slot.enable_requested = false;
        slot.fresh_enable = false;
    }
    if (enable_event) {
        if (raw.enabled && neutral) {
            slot.enable_requested = true;
            slot.fresh_enable = true;
        } else {
            slot.enable_requested = false;
            slot.fresh_enable = false;
        }
    }
    if (!raw.enabled) {
        slot.armed = false;
        slot.enable_requested = false;
        slot.fresh_enable = false;
    }

    slot.prev_valid = true;
    slot.prev_sa = raw.sa;
    slot.prev_sc = raw.sc;
    slot.prev_sd = raw.enabled ? config_.sd_enable : config_.sd_disable;
}

void ManagerCore::receive_gamepad(const GamepadRaw & raw, TimePoint received_at)
{
    SourceSlot & slot = gamepad_;
    if (!raw.online) {
        slot.has_sample = true;
        slot.online_flag = false;
        slot.received_at = received_at;
        slot.gamepad = raw;
        if (raw.disable_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disable_seq;
        }
        slot.prev_valid = false;
        slot.prev_buttons = 0U;
        slot.has_operation = false;
        reset_authorization(slot);
        note_selection(slot, false, false, false, false);
        return;
    }

    const bool had_sample = slot.has_sample;
    const bool was_online = slot.has_sample && slot.online_flag;
    const bool stream_changed = had_sample &&
        (raw.receiver_session != slot.seen_receiver_session ||
        raw.session != slot.seen_gamepad_session);
    const bool stale_sequence = had_sample && !stream_changed &&
        raw.sequence < slot.seen_gamepad_sequence;
    if (stale_sequence) {
        // Out-of-order packet from the current stream: ignore completely.
        return;
    }
    const bool duplicate_sequence = had_sample && !stream_changed &&
        raw.sequence == slot.seen_gamepad_sequence;
    if (duplicate_sequence) {
        // Receiver heartbeat repeats the last packet: never refresh liveness,
        // state, activity, or button edges.
        return;
    }
    const bool timeout_gap = had_sample && received_at >= slot.received_at &&
        received_at - slot.received_at > source_timeout_;
    const bool gap = !had_sample || !was_online || stream_changed || timeout_gap;
    if (stream_changed || !had_sample || raw.sequence > slot.seen_gamepad_sequence) {
        slot.seen_receiver_session = raw.receiver_session;
        slot.seen_gamepad_session = raw.session;
        slot.seen_gamepad_sequence = raw.sequence;
    }
    bool disable_event = false;
    if (gap) {
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        slot.seen_disable_seq = raw.disable_seq;
    } else if (raw.disable_seq != slot.seen_disable_seq) {
        // Persistent source-side disable event (B press edge or disconnect)
        // survives lost datagrams/frames. Never infer disable from a normal
        // sequence gap alone.
        disable_event = true;
        if (raw.disable_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disable_seq;
        }
    }

    slot.has_sample = true;
    slot.online_flag = true;
    slot.received_at = received_at;
    slot.gamepad = raw;
    // Gamepad binds Swerve/Gimbal/Arm only; gantry remains independently false.
    note_selection(slot, true, true, true, false);
    if (gamepad_control_active(raw, config_)) {
        slot.has_operation = true;
        slot.last_operation = received_at;
    }

    if (!slot.armed && !gamepad_neutral(raw, config_)) {
        slot.enable_requested = false;
        slot.fresh_enable = false;
    }
    const bool b_pressed = (raw.buttons & kGamepadB) != 0U;
    if (disable_event || b_pressed) {
        // B/persistent disable has priority over A in the same frame and is
        // latched until the next tick.
        slot.disable_event_pending = true;
        slot.armed = false;
        slot.enable_requested = false;
        slot.fresh_enable = false;
    } else if (slot.prev_valid) {
        const bool a_pressed = (raw.buttons & kGamepadA) != 0U;
        const bool prev_a = (slot.prev_buttons & kGamepadA) != 0U;
        if (a_pressed && !prev_a && !slot.disable_event_pending &&
            gamepad_neutral(raw, config_)) {
            slot.requested_at = received_at;
            if (!slot.armed) {
                slot.enable_requested = true;
            }
            slot.fresh_enable = true;
        }
    }
    slot.prev_valid = true;
    slot.prev_buttons = raw.buttons;
}

std::string ManagerCore::choose_source(TimePoint now, bool joint_follow) const
{
    const auto * active = selected_source_.empty() ? nullptr : &slot_for(selected_source_);
    const bool keep = active && slot_online(*active, now) &&
        std::find(priority_.begin(), priority_.end(), selected_source_) != priority_.end();
    // 从臂独立传输，主设备回中不能代表跟随已结束。撤权、离线仍走原分支。
    if (keep && active->armed && joint_follow &&
        (active == &gamepad_ ||
         (active == &et08_ && active->et08.sd == config_.sd_enable &&
          active->et08.sa == config_.sa_arm && active->et08.sc == config_.sc_arm_teleop &&
          !active->et08_handover_pending))) {
        return selected_source_;
    }
    // 撤权优先，切换后的中性拍也不允许第二个申请插队。
    if (keep && (active->disable_event_pending || active->enable_requested ||
        (active->armed && !is_idle(*active, now)))) {
        return selected_source_;
    }
    for (const auto & source : priority_) {
        const auto & slot = slot_for(source);
        if (!slot.fresh_enable || !slot.enable_requested || slot.disable_event_pending ||
            !slot_online(slot, now) || slot.requested_at > now ||
            now - slot.requested_at > source_timeout_) {
            continue;
        }
        // 按申请时刻判断，防止忙时请求恰好跨过空闲期限。
        if (keep && active->armed && !is_idle(*active, slot.requested_at)) {
            continue;
        }
        const bool neutral = source == kSourceEt08 ?
            sticks_neutral(slot.et08, config_) : gamepad_neutral(slot.gamepad, config_);
        if (neutral) {
            return source;
        }
    }
    return (keep && active->armed) ? selected_source_ : "";
}

void ManagerCore::authorize_keyboard(
    SourceSlot & active, bool & force_neutral)
{
    if (active.disable_event_pending) {
        const bool keep_enable = active.enable_requested;
        reset_all_authorizations();
        active.enable_requested = keep_enable;
        force_neutral = true;
    } else if (!active.keyboard.enabled) {
        reset_other_authorizations(active);
        active.armed = false;
        active.enable_requested = false;
        force_neutral = true;
    } else if (!active.armed && !force_neutral) {
        if (active.enable_requested) {
            active.armed = true;
            active.enable_requested = false;
        } else {
            force_neutral = true;
        }
    } else if (active.armed) {
        active.enable_requested = false;
    }
    active.fresh_enable = false;
}

void ManagerCore::authorize_et08(
    SourceSlot & active, bool neutral, bool & force_neutral)
{
    if (active.disable_event_pending) {
        reset_all_authorizations();
        force_neutral = true;
    } else {
        const uint8_t sd = active.et08.sd;
        const bool enabled = sd == config_.sd_enable;
        const bool disabled = sd == config_.sd_disable;
        if (!enabled && !disabled) {
            reset_all_authorizations();
            force_neutral = true;
        } else if (!enabled) {
            reset_other_authorizations(active);
            active.armed = false;
            active.enable_requested = false;
            force_neutral = true;
        } else if (!active.armed) {
            if (!force_neutral && active.enable_requested && neutral) {
                active.armed = true;
                active.enable_requested = false;
            } else {
                force_neutral = true;
            }
        }
    }
    active.fresh_enable = false;
}

void ManagerCore::authorize_gamepad(
    SourceSlot & active, bool & force_neutral)
{
    const bool b_pressed = (active.gamepad.buttons & kGamepadB) != 0U;
    if (active.disable_event_pending || b_pressed) {
        reset_all_authorizations();
        force_neutral = true;
    } else if (!active.armed && !force_neutral) {
        if (active.enable_requested && gamepad_neutral(active.gamepad, config_)) {
            active.armed = true;
            active.enable_requested = false;
        } else {
            force_neutral = true;
        }
    } else if (active.armed) {
        active.enable_requested = false;
    }
    active.fresh_enable = false;
}

OperatorOutput ManagerCore::update(TimePoint now, bool joint_follow)
{
    ++sequence_;
    expire_stale_sources(now);

    const std::string next = choose_source(now, joint_follow);
    bool force_neutral = false;
    if (next != selected_source_) {
        const auto requested_at = next.empty() ? TimePoint{} : slot_for(next).requested_at;
        selected_source_ = next;
        // 失选时保留已回中的 SD=2 基线，防止丢掉下一拍新的使能边沿。
        if (!next.empty()) {
            reset_all_authorizations();
            // choose_source 只允许本拍回中的显式申请建立新授权。
            auto & incoming = slot_for(next);
            incoming.enable_requested = true;
            incoming.requested_at = requested_at;
        }
        force_neutral = true;
    }

    // 未获准的申请当拍消费，保留遥控器已经观察到的回中释放。
    for (SourceSlot * slot : {&et08_, &gamepad_, &keyboard_}) {
        if (selected_source_.empty() || slot != &slot_for(selected_source_)) {
            slot->armed = false;
            slot->enable_requested = false;
            slot->fresh_enable = false;
            slot->disable_event_pending = false;
        }
    }
    OperatorOutput output = neutral_output(selected_source_);
    if (selected_source_.empty()) {
        reset_channel_epochs();
        output.sequence = sequence_;
        return output;
    }

    SourceSlot & active = slot_for(selected_source_);
    if (!active.armed && active.enable_requested &&
        (now < active.requested_at || now - active.requested_at > source_timeout_)) {
        active.enable_requested = false;
    }
    if (!slot_online(active, now)) {
        reset_channel_epochs();
        output.sequence = sequence_;
        return output;
    }

    const bool neutral = selected_source_ == kSourceEt08 ?
        sticks_neutral(active.et08, config_) :
        (selected_source_ == kSourceKeyboard ?
        sticks_neutral(active.keyboard, config_) :
        gamepad_neutral(active.gamepad, config_));

    if (selected_source_ == kSourceKeyboard) {
        authorize_keyboard(active, force_neutral);
    } else if (selected_source_ == kSourceEt08) {
        authorize_et08(active, neutral, force_neutral);
    } else {
        authorize_gamepad(active, force_neutral);
    }

    if (force_neutral || !active.armed) {
        reset_channel_epochs();
        output = neutral_output(selected_source_);
        output.sequence = sequence_;
        return output;
    }

    const bool zero_motion = (selected_source_ == kSourceKeyboard ||
        selected_source_ == kSourceGamepad) && is_idle(active, now);
    bool globally_enabled = false;
    if (selected_source_ == kSourceGamepad) {
        output = map_gamepad(
            active.gamepad, config_, zero_motion, globally_enabled);
    } else {
        output = map_source(
            selected_source_, active, config_, zero_motion, globally_enabled);
    }
    if (!globally_enabled) {
        reset_channel_epochs();
        output = neutral_output(selected_source_);
    } else if (!update_channel_epochs(active, output, now)) {
        reset_channel_epochs();
        active.armed = false;
        active.enable_requested = false;
        output = neutral_output(selected_source_);
    }
    output.sequence = sequence_;
    return output;
}

OperatorOutput ManagerCore::map_source(
    const std::string & source,
    const SourceSlot & slot,
    const MappingConfig & config,
    bool zero_motion,
    bool & globally_enabled) const
{
    Et08Raw raw;
    if (source == kSourceEt08) {
        raw = slot.et08;
    } else {
        raw.online = slot.keyboard.online;
        raw.sa = slot.keyboard.sa;
        raw.sb = 0;
        raw.sc = slot.keyboard.sc;
        raw.sd = slot.keyboard.enabled ? config.sd_enable : config.sd_disable;
        raw.right_stick_x = slot.keyboard.right_stick_x;
        raw.right_stick_y = slot.keyboard.right_stick_y;
        raw.left_stick_x = slot.keyboard.left_stick_x;
        raw.left_stick_y = slot.keyboard.left_stick_y;
    }

    OperatorOutput out = neutral_output(source);
    globally_enabled = false;
    if (!raw.online || raw.sd != config.sd_enable) {
        return out;
    }
    globally_enabled = true;

    // Raw counts become per-axis normalized values in [-1, 1].
    const Vec2 right_stick = normalize_et08_stick(
        raw.right_stick_x, raw.right_stick_y, config, zero_motion);
    const Vec2 left_stick = normalize_et08_stick(
        raw.left_stick_x, raw.left_stick_y, config, zero_motion);

    if (raw.sa == config.sa_arm) {
        const bool et08_source = source == kSourceEt08;
        const bool handover_blocked = et08_source && slot.et08_handover_pending;
        if (et08_source && raw.sc == config.sc_arm_lock) {
            // ET08 SA=1 SC=3 (center): gantry manual control, arm idle lock.
            // While a handover waits for neutral, gantry stays Lock/Disabled.
            out.arm_mode = kArmLock;
            if (!handover_blocked) {
                out.gantry_manual_control = true;
                out.gantry_vx_ratio = right_stick.y;
                out.gantry_vy_ratio = right_stick.x;
            }
        } else if (handover_blocked) {
            // Uncentered arm/gantry handover: arm locks posture and no motion.
            out.arm_mode = kArmLock;
        } else {
            out.arm_manual_control = true;
            if (raw.sc == config.sc_arm_teleop) {
                out.arm_mode = kArmTeleop;
                out.arm_vx = config.arm_vx_sign * right_stick.y * config.arm_max_vx;
                out.arm_vy = config.arm_vy_sign * right_stick.x * config.arm_max_vy;
                out.arm_vz = config.arm_vz_sign * left_stick.y * config.arm_max_vz;
                out.arm_wz = config.arm_wz_sign * left_stick.x * config.arm_max_wz;
            } else if (raw.sc == config.sc_arm_gravity) {
                out.arm_mode = kArmGravity;
            } else {
                out.arm_mode = kArmLock;
            }
        }
    } else if (raw.sa == config.sa_swerve_gimbal) {
        if (raw.sc >= 1 && raw.sc <= 3) {
            out.swerve_manual_control = true;
            out.gimbal_manual_control = true;
            out.chassis_vx =
                config.chassis_vx_sign * right_stick.y * config.chassis_max_vx;
            out.chassis_vy =
                config.chassis_vy_sign * right_stick.x * config.chassis_max_vy;
            out.chassis_wz = left_stick.y * config.chassis_max_wz;
            out.gimbal_yaw_rate =
                config.gimbal_yaw_sign * left_stick.x * config.gimbal_max_yaw_rate;
        }
    }
    return out;
}

OperatorOutput ManagerCore::map_gamepad(
    const GamepadRaw & raw,
    const MappingConfig & config,
    bool zero_motion,
    bool & globally_enabled) const
{
    OperatorOutput out = neutral_output(kSourceGamepad);
    globally_enabled = false;
    if (!raw.online) {
        return out;
    }
    globally_enabled = true;
    out.swerve_manual_control = true;
    out.gimbal_manual_control = true;
    out.arm_manual_control = true;
    out.arm_mode = kArmTeleop;
    if (zero_motion) {
        return out;
    }

    const Vec2 left = normalize_gamepad_stick(
        raw.left_stick_x, raw.left_stick_y, config.deadband);
    const Vec2 right = normalize_gamepad_stick(
        raw.right_stick_x, raw.right_stick_y, config.deadband);
    out.chassis_vx = left.y * config.chassis_max_vx;
    out.chassis_vy = -left.x * config.chassis_max_vy;
    out.chassis_wz = config.chassis_max_wz *
        (button_value(raw.buttons, kGamepadLeftThumb) -
         button_value(raw.buttons, kGamepadRightThumb));

    out.arm_vx = right.y * config.arm_max_vx;
    out.arm_vy = -right.x * config.arm_max_vy;
    const double left_trigger = normalize_gamepad_trigger(raw.left_trigger);
    const double right_trigger = normalize_gamepad_trigger(raw.right_trigger);
    out.arm_vz = config.arm_vz_sign *
        (right_trigger - left_trigger) * config.arm_max_vz;

    const double roll = button_value(raw.buttons, kGamepadX) -
        button_value(raw.buttons, kGamepadY);
    const double pitch_up = button_value(raw.buttons, kGamepadDpadUp) -
        button_value(raw.buttons, kGamepadDpadDown);
    const double yaw_left = button_value(raw.buttons, kGamepadDpadLeft) -
        button_value(raw.buttons, kGamepadDpadRight);
    out.arm_wx = config.arm_wx_sign * roll * config.arm_max_wx;
    out.arm_wy = config.arm_wy_sign * pitch_up * config.arm_max_wy;
    out.arm_wz = config.arm_wz_sign * yaw_left * config.arm_max_wz;

    const double gimbal_left = button_value(raw.buttons, kGamepadLeftShoulder) -
        button_value(raw.buttons, kGamepadRightShoulder);
    out.gimbal_yaw_rate = config.gimbal_yaw_sign *
        gimbal_left * config.gimbal_max_yaw_rate;
    return out;
}

}  // namespace engibot_manager
