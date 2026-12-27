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
        uint8_t et08_mode_sa{0};    // ET08 去抖后的 SA/SB（SC=1/3 发射状态用）
        uint8_t et08_mode_sb{0};
        bool et08_fire_latched{false};
        bool et08_preheated{false}; // SC=3 SA=2 预热档稳定后才放行连发/自瞄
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
        // ET08 发射状态（SC=1 底盘 / SC=3 龙门+发射四轴 的 SA/SB 组合，code=sa<<4|sb）去抖：
        // 连续稳定 150ms 才生效，防止拨档经过相邻档误触发。
        uint8_t et08_mode_candidate{0};
        uint8_t et08_mode_stable{0};
        TimePoint et08_mode_since{};
        // 发射使能锁存：SC=3 内 SA 由 1(安全) 拨到 2(发射) 才放行连发/自瞄，
        // 防止带着 SA=2 切进 SC=3 直接开火；SA 回 1、离开 SC=3、失能/失权即解除。
        bool et08_fire_latched{false};
        // 预热闸门：SC=3 SA=2 内 SB=3(预热) 稳定后才放行之后拨到 连发/自瞄，直接进连发/自瞄无效；
        // SA 回 1、离开 SC=3、失能/失权即清除（摩擦轮停转后必须重新预热）。
        bool et08_preheated{false};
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
