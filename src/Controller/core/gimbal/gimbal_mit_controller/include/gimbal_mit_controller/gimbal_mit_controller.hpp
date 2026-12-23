#ifndef GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_
#define GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_controller_base.hpp"
#include "engibot_controller_base/mit_gains.hpp"
#include "gimbal_mit_controller/gimbal_reference.hpp"

namespace engibot_controller
{

struct GimbalReference
{
    std::array<double, gimbal_reference::joint_count> velocity{};
};

class GimbalMitController final
    : public MitControllerBase<gimbal_reference::joint_count, GimbalReference>
{
public:
    // ROS 接口
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    // 链式接口
    std::vector<std::string> reference_names() const override;
    bool on_set_chained_mode(bool chained_mode) override;

private:
    // 生命周期
    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void reset_controller() override;
    void cleanup_controller() override;

    // 常量与类型
    struct ReferenceCache
    {
        std::uint64_t epoch{0};
        mit::TimePoint accepted_at{};
        mit::TimePoint command_received_at{};
        Reference reference{};
    };

    // 参考、反馈与电机使能
    bool bind_joint_interfaces();
    void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) override;
    bool read_reference(
        mit::TimePoint now, const Authorization & authorization, Reference & reference) override;
    bool require_disabled_feedback() const override { return true; }
    void on_invalid_reference(mit::TimePoint now) override { discard_command(now); }
    void on_motor_fault(mit::TimePoint now) override { discard_command(now); }

    // 输出与复位
    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) override;
    void on_command_error(mit::TimePoint now) override;
    void clear_reference_cache() override;
    void discard_command(mit::TimePoint now);

    // 首次实际执行零速参考时锁存，等待使能期间不提前取角。
    std::optional<double> hold_position_;
    mit::JointGains<gimbal_reference::joint_count> gains_{};

    // 跨拍状态
    ReferenceCache reference_cache_{};
    mit::TimePoint cleared_at_{};
};

}  // namespace engibot_controller

#endif  // GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_
