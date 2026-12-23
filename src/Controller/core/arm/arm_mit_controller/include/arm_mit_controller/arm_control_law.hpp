#ifndef ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_
#define ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_

#include <array>
#include <cstdint>

#include "arm_mit_controller/arm_reference.hpp"
#include "engibot_control/control/control_law_base.hpp"
#include "engibot_controller_base/mit_gains.hpp"

namespace engibot_controller
{

// 物理执行状态：释放不生成阻抗命令，其余三态由一个 switch 生成 MIT 命令。
enum class ArmControlState : std::uint8_t
{
    Disable,
    Gravity,
    Tracking,
    Hold,
};

inline ArmControlState control_state_from_execution_mode(std::uint8_t execution_mode)
{
    namespace ref = engibot_controller::arm_reference;

    switch (execution_mode) {
        case ref::execution_gravity:
            return ArmControlState::Gravity;
        case ref::execution_tracking:
            return ArmControlState::Tracking;
        case ref::execution_hold:
            return ArmControlState::Hold;
        default:
            return ArmControlState::Disable;
    }
}

struct ArmState
{
    std::array<double, arm_reference::joint_count> position{};
    std::array<double, arm_reference::joint_count> velocity{};
    std::array<double, arm_reference::joint_count> effort{};
};

struct ArmTarget
{
    std::array<double, arm_reference::joint_count> position{};
    std::array<double, arm_reference::joint_count> velocity{};
    bool valid{false};
};

struct ArmGravityCompensation
{
    std::array<double, arm_reference::joint_count> gravity_torque{};
    bool valid{false};
};

struct ArmCommand
{
    std::array<double, arm_reference::joint_count> position{};
    std::array<double, arm_reference::joint_count> velocity{};
    std::array<double, arm_reference::joint_count> effort{};
    std::array<double, arm_reference::joint_count> kp{};
    std::array<double, arm_reference::joint_count> kd{};
};

struct ArmControlInput
{
    ArmControlState state{ArmControlState::Disable};
    ArmTarget target{};
    ArmGravityCompensation gravity{};
    std::array<double, arm_reference::joint_count> hold_position{};
};

// 三态控制律共用同一比例/阻尼与重力前馈参数；锁姿使用锁存的关节位置。
class ArmControlLaw final
    : public engibot_control::ControlLawBase<ArmState, ArmControlInput, ArmCommand>
{
public:
    void configure(
        const mit::JointGains<arm_reference::joint_count> & hold_gains,
        const mit::JointGains<arm_reference::joint_count> & tracking_gains,
        const std::array<double, arm_reference::joint_count> & gravity_kd);

    bool compute(
        const ArmState & state,
        const ArmControlInput & reference,
        double dt,
        ArmCommand & command) override;

private:
    mit::JointGains<arm_reference::joint_count> hold_gains_{};
    mit::JointGains<arm_reference::joint_count> tracking_gains_{};
    std::array<double, arm_reference::joint_count> gravity_kd_{};
};

}  // namespace engibot_controller

#endif  // ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_
