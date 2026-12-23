#ifndef SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
#define SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_controller_base.hpp"
#include "swerve_mit_controller/swerve_reference.hpp"

namespace engibot_controller
{

struct SwerveReference
{
    std::array<double, swerve_reference::joint_count> effort{};
};

class SwerveMitController final
    : public MitControllerBase<swerve_reference::joint_count, SwerveReference>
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

    // 常量与类型：joints_ 前四轴是驱动，后四轴是舵向；两组均按左前、左后、右后、右前排列。
    struct ReferenceCache
    {
        std::uint64_t epoch{0};
        mit::TimePoint accepted_at{};
        Reference reference{};
    };

    // 参考、反馈与电机使能
    bool bind_joint_interfaces();
    void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) override;
    bool read_reference(
        mit::TimePoint now, const Authorization & authorization, Reference & reference) override;
    bool enable_feedback_only() const override { return true; }

    // 输出与复位
    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) override;
    void on_command_error(mit::TimePoint now) override;
    void clear_reference_cache() override;

    // 跨拍状态
    ReferenceCache reference_cache_{};
};

}  // namespace engibot_controller

#endif  // SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
