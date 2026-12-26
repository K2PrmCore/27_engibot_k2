#include "engibot_manager/manager_core.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>

namespace engibot_manager
{

namespace command_constants = engibot_interfaces::command_constants;

using command_constants::kSourceEt08;
using command_constants::kSourceGamepad;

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
    return source == kSourceGamepad ? gamepad_ : et08_;
}

const ManagerCore::SourceSlot & ManagerCore::slot_for(const std::string & source) const
{
    return source == kSourceGamepad ? gamepad_ : et08_;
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
    // 保留最近一次有效在线帧的摇杆去向基线：授权边界只清除阻断标志，
    // 使重新武装后的首帧若改变去向且未回中，仍能被交接门控捕获。
    // 游戏手柄虚拟布局在每个授权边界立即恢复默认 SC=1/SA=1/SB=1。
    slot.handover_pending = false;
    slot.gamepad_layout = GamepadVirtualSwitches{};
}

void ManagerCore::reset_gamepad_state(SourceSlot & slot)
{
    slot.gamepad_layout = GamepadVirtualSwitches{};
    slot.handover_pending = false;
    slot.prev_destination = input_stick_destination(
        slot.gamepad_layout.sc, slot.gamepad_layout.sa);
    slot.prev_destination_valid = true;
}

void ManagerCore::update_handover_gate(
    SourceSlot & slot, InputStickDestination destination, bool gap, bool neutral)
{
    if (gap || !slot.prev_destination_valid) {
        slot.handover_pending = false;
    } else if (destination != slot.prev_destination && !neutral) {
        slot.handover_pending = true;
    }
    if (neutral) {
        slot.handover_pending = false;
    }
    slot.prev_destination = destination;
    slot.prev_destination_valid = true;
}

void ManagerCore::reset_all_authorizations()
{
    reset_authorization(et08_);
    reset_authorization(gamepad_);
}

void ManagerCore::reset_other_authorizations(const SourceSlot & active)
{
    if (&active != &et08_) {
        reset_authorization(et08_);
    }
    if (&active != &gamepad_) {
        reset_authorization(gamepad_);
    }
}

void ManagerCore::expire_stale_sources(TimePoint now)
{
    for (SourceSlot * slot : {&et08_, &gamepad_}) {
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

ManagerCore::StatusSnapshot ManagerCore::status(TimePoint now) const
{
    StatusSnapshot snap;
    snap.source = selected_source_;
    snap.generation = authorization_generation_;
    snap.sequence = sequence_;
    if (selected_source_.empty()) {
        return snap;
    }
    const SourceSlot & active = slot_for(selected_source_);
    snap.online = slot_online(active, now);
    snap.armed = active.armed;
    snap.zero_motion = is_idle(active, now);
    snap.handover_blocked = active.handover_pending;
    if (selected_source_ == kSourceGamepad) {
        snap.scene = active.gamepad_layout.sc;
        snap.sa = active.gamepad_layout.sa;
        snap.sb = active.gamepad_layout.sb;
        snap.fric_armed = active.gamepad_layout.shooter_fric_armed;
        snap.shooter_gravity = active.gamepad_layout.shooter_gravity_armed;
    } else {
        snap.scene = active.raw.sc;
        snap.sa = active.raw.sa;
        snap.sb = active.raw.sb;
    }
    snap.destination = static_cast<uint8_t>(
        input_stick_destination(snap.scene, snap.sa));
    return snap;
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

uint64_t ManagerCore::allocate_generation()
{
    ++authorization_generation_;
    if (authorization_generation_ == 0) {
        authorization_generation_ = 1;
    }
    return authorization_generation_;
}

void ManagerCore::revoke_if_authorized()
{
    if (authorized_active_) {
        allocate_generation();
        authorized_active_ = false;
    }
}

void ManagerCore::receive_input(const InputStateRaw & raw, TimePoint received_at)
{
    if (raw.source != kSourceGamepad && raw.source != kSourceEt08) {
        return;
    }
    SourceSlot & slot = slot_for(raw.source);
    if (raw.stream_session == 0) {
        slot.has_sample = true;
        slot.online_flag = false;
        slot.received_at = received_at;
        slot.raw = raw;
        slot.prev_valid = false;
        slot.has_operation = false;
        slot.prev_destination = InputStickDestination::Idle;
        slot.prev_destination_valid = false;
        reset_authorization(slot);
        return;
    }
    const bool had_sample = slot.has_sample;
    const bool was_online = slot.has_sample && slot.online_flag;
    if (had_sample && raw.stream_session < slot.seen_stream_session) {
        return;
    }
    if (had_sample && raw.stream_session == slot.seen_stream_session &&
        raw.packet_sequence <= slot.seen_packet_sequence) {
        return;
    }
    if (raw.packet_sequence == 0) {
        return;
    }
    const bool stream_changed = had_sample &&
        raw.stream_session != slot.seen_stream_session;
    const bool timeout_gap = had_sample && was_online && received_at >= slot.received_at &&
        received_at - slot.received_at > source_timeout_;
    const bool gap = !had_sample || !was_online || stream_changed || timeout_gap;
    if (stream_changed || !had_sample) {
        slot.seen_stream_session = raw.stream_session;
    }
    slot.seen_packet_sequence = raw.packet_sequence;
    if (gap) {
        slot.prev_valid = false;
        slot.has_operation = false;
        reset_authorization(slot);
        slot.seen_disable_seq = raw.disconnect_seq;
    }
    slot.has_sample = true;
    slot.online_flag = raw.is_online;
    slot.received_at = received_at;
    slot.raw = raw;
    if (raw.source == kSourceEt08) {
        update_et08(slot, raw, received_at, gap);
    } else {
        update_gamepad(slot, raw, received_at, gap);
    }
}

void ManagerCore::update_et08(
    SourceSlot & slot, const InputStateRaw & raw, TimePoint received_at, bool gap)
{
    if (!raw.is_online) {
        if (raw.disconnect_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disconnect_seq;
        }
        slot.prev_valid = false;
        slot.has_operation = false;
        slot.prev_destination = InputStickDestination::Idle;
        slot.prev_destination_valid = false;
        reset_authorization(slot);
        return;
    }
    const bool disabled = raw.sd == config_.sd_disable;
    const bool enabled = raw.sd == config_.sd_enable;
    const bool invalid_switch = !disabled && !enabled;
    const bool neutral = sticks_neutral(raw, config_);
    const bool stick = !neutral;
    const bool mode_edge = !gap && slot.prev_valid &&
        (raw.sa != slot.prev_sa || raw.sb != slot.prev_sb ||
         raw.sc != slot.prev_sc || raw.sd != slot.prev_sd);
    bool disable_event = false;
    if (!gap && raw.disconnect_seq != slot.seen_disable_seq) {
        disable_event = true;
        if (raw.disconnect_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disconnect_seq;
        }
    }
    if (enabled && !disable_event) {
        // 摇杆去向由 SC 场景 + SA 档位查表得到；去向变化时若非 neutral 则先阻断，
        // 直到全部摇杆回中再进入目标布局，避免切换后机构突然获得非零摇杆命令。
        const InputStickDestination destination =
            input_stick_destination(raw.sc, raw.sa);
        update_handover_gate(slot, destination, gap, neutral);
    } else {
        slot.handover_pending = false;
        slot.prev_destination_valid = false;
    }
    if (stick || mode_edge || (disable_event && selected_source_ == kSourceEt08)) {
        slot.has_operation = true;
        slot.last_operation = received_at;
    }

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
    slot.prev_sb = raw.sb;
    slot.prev_sc = raw.sc;
    slot.prev_sd = raw.sd;
}

void ManagerCore::update_gamepad(
    SourceSlot & slot, const InputStateRaw & raw, TimePoint received_at, bool gap)
{
    if (!raw.is_online) {
        if (raw.disconnect_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disconnect_seq;
        }
        slot.prev_valid = false;
        slot.prev_buttons = 0U;
        slot.has_operation = false;
        reset_authorization(slot);
        reset_gamepad_state(slot);
        return;
    }
    const bool neutral = gamepad_neutral(raw, config_);
    const bool sticks_centered = gamepad_sticks_neutral(raw, config_);
    if (gamepad_control_active(raw, config_)) {
        slot.has_operation = true;
        slot.last_operation = received_at;
    }
    if (!slot.armed && !neutral) {
        slot.enable_requested = false;
        slot.fresh_enable = false;
    }
    bool disable_event = false;
    if (!gap && raw.disconnect_seq != slot.seen_disable_seq) {
        disable_event = true;
        if (raw.disconnect_seq > slot.seen_disable_seq) {
            slot.seen_disable_seq = raw.disconnect_seq;
        }
    }
    const bool b_pressed = (raw.buttons & gamepad_buttons::kB) != 0U;
    if (disable_event || b_pressed) {
        slot.disable_event_pending = true;
        slot.armed = false;
        slot.enable_requested = false;
        slot.fresh_enable = false;
        reset_gamepad_state(slot);
    } else if (slot.prev_valid) {
        const bool a_pressed = (raw.buttons & gamepad_buttons::kA) != 0U;
        const bool prev_a = (slot.prev_buttons & gamepad_buttons::kA) != 0U;
        if (a_pressed && !prev_a && !slot.disable_event_pending && neutral) {
            slot.requested_at = received_at;
            if (!slot.armed) {
                slot.enable_requested = true;
            }
            slot.fresh_enable = true;
        }
    }
    if (slot.armed && !gap && !disable_event && !b_pressed) {
        // 虚拟 SC/SA/SB 只在 online 且 armed 的合法会话内按按钮上升沿锁存；
        // 未武装/撤权/断线时在下面恢复默认 SC=1/SA=1/SB=1。
        const bool prev_shooter_gravity = slot.gamepad_layout.shooter_gravity_armed;
        if (slot.prev_valid) {
            slot.gamepad_layout = apply_gamepad_virtual_switch_edges(
                slot.gamepad_layout, slot.prev_buttons, raw.buttons);
        }
        const InputStickDestination destination = input_stick_destination(
            slot.gamepad_layout.sc, slot.gamepad_layout.sa);
        // 交接门控只看四轴是否回中（与 ET08 sticks_neutral 一致），虚拟按钮/扳机/按键不参与该门控。
        update_handover_gate(slot, destination, gap, sticks_centered);
        if (prev_shooter_gravity && !slot.gamepad_layout.shooter_gravity_armed &&
            !sticks_centered) {
            slot.handover_pending = true;
        }
    } else {
        reset_gamepad_state(slot);
    }
    slot.prev_valid = true;
    slot.prev_buttons = raw.buttons;
}

std::string ManagerCore::choose_source(TimePoint now) const
{
    const auto * active = selected_source_.empty() ? nullptr : &slot_for(selected_source_);
    const bool keep = active && slot_online(*active, now) &&
        std::find(priority_.begin(), priority_.end(), selected_source_) != priority_.end();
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
            sticks_neutral(slot.raw, config_) : gamepad_neutral(slot.raw, config_);
        if (neutral) {
            return source;
        }
    }
    return (keep && active->armed) ? selected_source_ : "";
}

void ManagerCore::authorize_et08(
    SourceSlot & active, bool neutral, bool & force_neutral)
{
    if (active.disable_event_pending) {
        reset_all_authorizations();
        force_neutral = true;
    } else {
        const uint8_t sd = active.raw.sd;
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
    const bool b_pressed = (active.raw.buttons & gamepad_buttons::kB) != 0U;
    if (active.disable_event_pending || b_pressed) {
        reset_all_authorizations();
        force_neutral = true;
    } else if (!active.armed && !force_neutral) {
        if (active.enable_requested && gamepad_neutral(active.raw, config_)) {
            active.armed = true;
            active.enable_requested = false;
            // 新授权会话从默认 SC=1、SA=1、SB=1(锁) 开始，方向基线同步为默认布局。
            reset_gamepad_state(active);
        } else {
            force_neutral = true;
        }
    } else if (active.armed) {
        active.enable_requested = false;
    }
    active.fresh_enable = false;
}

OperatorOutput ManagerCore::update(TimePoint now)
{
    ++sequence_;
    expire_stale_sources(now);

    const std::string next = choose_source(now);
    bool force_neutral = false;
    if (next != selected_source_) {
        const TimePoint requested_at = next.empty() ?
            TimePoint{} : slot_for(next).requested_at;
        selected_source_ = next;
        allocate_generation();
        authorized_active_ = false;
        if (!next.empty()) {
            reset_all_authorizations();
            auto & incoming = slot_for(next);
            incoming.enable_requested = true;
            incoming.requested_at = requested_at;
        }
        force_neutral = true;
    }

    for (SourceSlot * slot : {&et08_, &gamepad_}) {
        if (selected_source_.empty() || slot != &slot_for(selected_source_)) {
            slot->armed = false;
            slot->enable_requested = false;
            slot->fresh_enable = false;
            slot->disable_event_pending = false;
        }
    }

    OperatorOutput output = neutral_output(selected_source_);
    if (selected_source_.empty()) {
        revoke_if_authorized();
        output.sequence = sequence_;
        output.authorization_generation = authorization_generation_;
        return output;
    }

    SourceSlot & active = slot_for(selected_source_);
    if (!active.armed && active.enable_requested &&
        (now < active.requested_at || now - active.requested_at > source_timeout_)) {
        active.enable_requested = false;
    }
    if (!slot_online(active, now)) {
        revoke_if_authorized();
        output.sequence = sequence_;
        output.authorization_generation = authorization_generation_;
        return output;
    }

    const bool neutral = selected_source_ == kSourceEt08 ?
        sticks_neutral(active.raw, config_) : gamepad_neutral(active.raw, config_);
    if (selected_source_ == kSourceEt08) {
        authorize_et08(active, neutral, force_neutral);
    } else {
        authorize_gamepad(active, force_neutral);
    }

    if (force_neutral || !active.armed) {
        revoke_if_authorized();
        output.sequence = sequence_;
        output.authorization_generation = authorization_generation_;
        return output;
    }

    const bool zero_motion = selected_source_ == kSourceGamepad && is_idle(active, now);
    bool globally_enabled = false;
    if (selected_source_ == kSourceGamepad) {
        output = map_gamepad(
            active.raw, config_, active.gamepad_layout,
            zero_motion, active.handover_pending, globally_enabled);
    } else {
        output = map_et08(
            active.raw, config_, active.handover_pending, globally_enabled);
    }
    if (!globally_enabled) {
        revoke_if_authorized();
        output = neutral_output(selected_source_);
        output.sequence = sequence_;
        output.authorization_generation = authorization_generation_;
        return output;
    }
    if (!authorized_active_) {
        allocate_generation();
        authorized_active_ = true;
    }
    output.sequence = sequence_;
    output.authorization_generation = authorization_generation_;
    return output;
}

}  // namespace engibot_manager
