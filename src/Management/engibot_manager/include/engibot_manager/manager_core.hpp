#ifndef ENGIBOT_MANAGER__MANAGER_CORE_HPP_
#define ENGIBOT_MANAGER__MANAGER_CORE_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "engibot_manager/input_mapping.hpp"

namespace engibot_manager
{

using TimePoint = std::chrono::steady_clock::time_point;

// 单一全局授权代次：武装、换源、撤销、重新武装安全边界时递增，
// 所有机构共用；未授权时为 0。
class ManagerCore
{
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

    // 只接收统一信封；同一 stream_session 的 packet_sequence 必须严格递增。
    void receive_input(const InputStateRaw & raw, TimePoint received_at);
    OperatorOutput update(TimePoint now);

    const std::string & active_source() const { return selected_source_; }
    bool source_armed(const std::string & source) const;

    struct StatusSnapshot
    {
        std::string source;
        bool online{false};
        bool armed{false};
        uint8_t scene{0};
        uint8_t sa{0};
        uint8_t sb{0};
        uint8_t destination{0};
        bool fric_armed{false};
        bool shooter_gravity{false};
        bool handover_blocked{false};
        bool zero_motion{false};
        uint64_t generation{0};
        uint64_t sequence{0};
    };
    StatusSnapshot status(TimePoint now) const;

private:
    struct SourceSlot
    {
        bool has_sample{false};
        bool online_flag{false};
        TimePoint received_at{};
        InputStateRaw raw{};
        bool prev_valid{false};
        uint8_t prev_sa{0};
        uint8_t prev_sb{0};
        uint8_t prev_sc{0};
        uint8_t prev_sd{0};
        InputStickDestination prev_destination{InputStickDestination::Idle};
        bool prev_destination_valid{false};
        bool handover_pending{false};
        GamepadVirtualSwitches gamepad_layout{};
        uint64_t seen_stream_session{0};
        uint64_t seen_packet_sequence{0};
        uint64_t seen_disable_seq{0};
        uint16_t prev_buttons{0};
        bool has_operation{false};
        TimePoint last_operation{};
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
    static void reset_gamepad_state(SourceSlot & slot);
    static void update_handover_gate(
        SourceSlot & slot, InputStickDestination destination, bool gap, bool neutral);
    void reset_all_authorizations();
    void reset_other_authorizations(const SourceSlot & active);
    void expire_stale_sources(TimePoint now);
    void authorize_et08(SourceSlot & active, bool neutral, bool & force_neutral);
    void authorize_gamepad(SourceSlot & active, bool & force_neutral);
    bool slot_online(const SourceSlot & slot, TimePoint now) const;
    bool is_idle(const SourceSlot & slot, TimePoint now) const;
    void update_et08(SourceSlot & slot, const InputStateRaw & raw, TimePoint received_at, bool gap);
    void update_gamepad(SourceSlot & slot, const InputStateRaw & raw, TimePoint received_at, bool gap);
    std::string choose_source(TimePoint now) const;
    uint64_t allocate_generation();
    void revoke_if_authorized();

    SourceSlot et08_;
    SourceSlot gamepad_;
    std::string selected_source_;
    uint64_t sequence_{0};
    uint64_t authorization_generation_{0};
    bool authorized_active_{false};
    MappingConfig config_;
    std::chrono::milliseconds source_timeout_{200};
    double idle_timeout_s_{0.5};
    std::vector<std::string> priority_{
        engibot_interfaces::command_constants::kSourceGamepad,
        engibot_interfaces::command_constants::kSourceEt08};
};

}  // namespace engibot_manager

#endif  // ENGIBOT_MANAGER__MANAGER_CORE_HPP_
