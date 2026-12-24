#ifndef ARM_CONTROLLER__INTERNAL__CARTESIAN_MOTION_HPP_
#define ARM_CONTROLLER__INTERNAL__CARTESIAN_MOTION_HPP_

#include <array>
#include <string>

#include "arm_controller/internal/arm_types.hpp"
#include "arm_controller/internal/arm_solver.hpp"

namespace engibot_controller
{

struct CartesianConfig
{
    std::string tip_link;

    double dls_lambda{0.05};
    double position_gain{3.0};
    double rotation_gain{3.0};

    std::array<double, arm_joint_count> joint_velocity_limit{};
    double soft_limit_margin{0.05};
};

// 末端速度跟踪：复用外部共享 ArmSolver，以正运动学、空间雅可比与 DLS 逆解生成下一拍关节参考。
class CartesianMotion
{
public:
    bool configure(
        const CartesianConfig & config,
        ArmSolver & solver,
        std::string & error);

    void enter(const ArmJointState & state);
    void exit();

    bool update(
        const ArmJointState & state,
        const CartesianTwist & twist,
        double dt,
        ArmJointState & setpoint);

private:
    ArmSolver * solver_{nullptr};
    CartesianConfig config_{};
    std::array<double, arm_joint_count> lower_limit_{};
    std::array<double, arm_joint_count> upper_limit_{};
    std::array<double, arm_joint_count> soft_lower_limit_{};
    std::array<double, arm_joint_count> soft_upper_limit_{};
    std::array<double, arm_joint_count> max_velocity_{};

    // 跨控制周期传递的参考状态
    arm_solver::JointVector q_ref_;
    arm_solver::Pose target_pose_{arm_solver::Pose::Identity()};

    bool pose_ready_{false};
    bool configured_{false};
};

}  // namespace engibot_controller

#endif  // ARM_CONTROLLER__INTERNAL__CARTESIAN_MOTION_HPP_
