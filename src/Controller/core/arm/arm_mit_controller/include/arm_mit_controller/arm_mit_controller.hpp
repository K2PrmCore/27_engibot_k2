#ifndef ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_
#define ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "arm_dynamics/arm_model.hpp"
#include "arm_mit_controller/arm_control_law.hpp"
#include "arm_mit_controller/arm_reference.hpp"
#include "engibot_controller_base/mit_controller_base.hpp"

namespace engibot_controller
{

// 机械臂每拍参考：实际执行状态和该拍使用的目标。
struct ArmReference
{
    ArmControlState state{ArmControlState::Disable};
    ArmTarget target{};
};

class ArmMitController final
    : public MitControllerBase<
          arm_reference::joint_count, ArmReference, arm_reference::count,
          arm_reference::reference_sequence, arm_reference::enable_epoch>
{
    using Base = MitControllerBase<
        arm_reference::joint_count, ArmReference, arm_reference::count,
        arm_reference::reference_sequence, arm_reference::enable_epoch>;

public:
    using Frame = std::array<double, arm_reference::count>;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    std::vector<std::string> reference_names() const override;
    bool on_set_chained_mode(bool chained_mode) override;

private:
    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void reset_controller() override;
    void cleanup_controller() override;

    bool bind_joint_interfaces();

    void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) override;
    ReferenceDecodeResult decode_reference(
        mit::TimePoint now, const Authorization & authorization,
        const Frame & frame, Reference & reference) override;
    void on_reference_cache_cleared() override;
    bool on_reference_unavailable(
        mit::TimePoint now, const Authorization & authorization,
        ReferenceLossReason reason, Reference & reference) override;
    void on_reference_released(mit::TimePoint now) override;
    void on_motor_fault(mit::TimePoint now) override;

    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) override;
    void on_command_error(mit::TimePoint now) override;

    ArmControlState fallback_without_robot_frame(
        mit::TimePoint now, std::uint64_t authorization_epoch);
    bool tracking_request_expired(mit::TimePoint now) const;
    bool compute_gravity_compensation();
    void disable();
    void clear_active_state();
    void clear_cached_target();

    std::array<double, arm_reference::joint_count> gravity_scale_{};
    ArmControlLaw control_law_;

    bool request_received_{false};
    mit::TimePoint tracking_requested_at_{};
    bool tracking_blocked_{false};
    std::uint64_t tracking_block_epoch_{0};
    ArmControlState last_selection_{ArmControlState::Disable};
    ArmControlState active_state_{ArmControlState::Disable};
    std::array<double, arm_reference::joint_count> hold_position_{};
    ArmState state_{};
    ArmModel gravity_model_;
    ArmGravityCompensation gravity_compensation_{};
};

}  // namespace engibot_controller

#endif  // ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_
