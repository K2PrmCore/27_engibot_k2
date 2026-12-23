#ifndef ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_
#define ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_

#include <array>
#include <cstdint>

#include "arm_mit_controller/arm_reference.hpp"
#include "arm_controller_interface/arm_constants.hpp"
#include "engibot_controller_base/mit_gains.hpp"

namespace engibot_arm_controller
{

using JointGains = engibot_controller::mit::JointGains<joint_count>;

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
    switch (execution_mode) {
        case arm_reference::execution_gravity:
            return ArmControlState::Gravity;
        case arm_reference::execution_tracking:
            return ArmControlState::Tracking;
        case arm_reference::execution_hold:
            return ArmControlState::Hold;
        default:
            return ArmControlState::Disable;
    }
}

struct ArmState
{
    std::array<double, joint_count> position{};
    std::array<double, joint_count> velocity{};
    std::array<double, joint_count> effort{};
};

struct ArmTarget
{
    std::array<double, joint_count> position{};
    std::array<double, joint_count> velocity{};
    bool valid{false};
};

struct ArmGravityCompensation
{
    std::array<double, joint_count> gravity_torque{};
    bool valid{false};
};

struct ArmCommand
{
    std::array<double, joint_count> position{};
    std::array<double, joint_count> velocity{};
    std::array<double, joint_count> effort{};
    std::array<double, joint_count> kp{};
    std::array<double, joint_count> kd{};
};

// 三态控制律共用同一比例/阻尼与重力前馈参数；锁姿使用锁存的关节位置。
class ArmControlLaw
{
public:
    void configure(
        const JointGains & hold_gains,
        const JointGains & tracking_gains,
        const std::array<double, joint_count> & gravity_kd);

    bool compute(
        ArmControlState state,
        const ArmState & feedback,
        const ArmTarget & target,
        const ArmGravityCompensation & gravity,
        const std::array<double, joint_count> & hold_position,
        ArmCommand & command) const;

private:
    JointGains hold_gains_{};
    JointGains tracking_gains_{};
    std::array<double, joint_count> gravity_kd_{};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MIT_CONTROLLER__ARM_CONTROL_LAW_HPP_
