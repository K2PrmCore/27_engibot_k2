#ifndef ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_
#define ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "arm_dynamics/arm_model.hpp"
#include "arm_mit_controller/arm_control_law.hpp"
#include "arm_mit_controller/arm_reference.hpp"
#include "engibot_controller_base/mit_controller_base.hpp"

namespace engibot_arm_controller
{

namespace operator_command = engibot_controller::operator_command;
namespace mit = engibot_controller::mit;

// 机械臂每拍参考：实际执行状态和该拍使用的目标。
struct ArmReference
{
    ArmControlState state{ArmControlState::Disable};
    ArmTarget target{};
};

class ArmMitController final
    : public engibot_controller::MitControllerBase<joint_count, ArmReference>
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
    // 当前选择的请求与目标缓存；request_received 与 reference.target.valid
    // 分开记录，使跟踪入口可以等待目标到达。
    struct ReferenceCache
    {
        std::uint64_t epoch{0};
        mit::TimePoint accepted_at{};
        Reference reference{};
        // 当前选择已收到请求或帧，即使目标还不可用（例如跟踪重同步入口）。
        bool request_received{false};
        mit::TimePoint tracking_requested_at{};
    };

    // 参考、反馈与电机使能
    bool bind_joint_interfaces();
    void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) override;
    bool read_reference(
        mit::TimePoint now, const Authorization & authorization, Reference & reference) override;
    void on_motor_fault(mit::TimePoint now) override;
    ArmControlState fallback_without_robot_frame(mit::TimePoint now);
    bool tracking_request_expired(mit::TimePoint now) const;

    // 输出与复位
    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double, JointCommands & commands) override;
    void on_command_error(mit::TimePoint now) override;
    bool write_commands(const JointCommands & commands) override;
    bool compute_gravity_compensation();
    void disable();
    void clear_active_state();
    void clear_reference_cache() override;
    void clear_cached_target();
    void accept_cached_target(
        std::uint64_t authorization_epoch, ArmControlState state,
        const ArmTarget & next, mit::TimePoint now);

    // 参数
    std::array<double, joint_count> gravity_scale_{};
    ArmControlLaw control_law_;

    // 跨拍状态
    ReferenceCache reference_cache_{};
    bool motor_fault_latched_{false};
    bool tracking_blocked_{false};
    // 最近一次接收的链路选择与当前实际输出的物理状态分开记录。
    ArmControlState last_selection_{ArmControlState::Disable};
    ArmControlState active_state_{ArmControlState::Disable};
    // 只有实际 Apply Hold 首次进入锁姿时由实测角更新。
    std::array<double, joint_count> hold_position_{};
    ArmState state_{};
    ArmModel gravity_model_;
    ArmGravityCompensation gravity_compensation_{};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MIT_CONTROLLER__ARM_MIT_CONTROLLER_HPP_
