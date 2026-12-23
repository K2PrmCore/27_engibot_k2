#ifndef ARM_MOTION_CONTROLLER__CARTESIAN_MOTION_HPP_
#define ARM_MOTION_CONTROLLER__CARTESIAN_MOTION_HPP_

#include <array>
#include <string>
#include <vector>

#include "arm_motion_controller/motion_types.hpp"
#include "arm_dynamics/arm_model.hpp"

namespace engibot_controller
{

struct CartesianConfig
{
    std::string tip_link;

    double dls_lambda{0.05};
    double position_gain{3.0};
    double rotation_gain{3.0};

    std::array<double, arm_reference::joint_count> joint_velocity_limit{};
    double soft_limit_margin{0.05};
};

// 末端速度跟踪：正运动学、空间雅可比与 DLS 逆解生成下一拍关节参考。
class CartesianMotion
{
public:
    bool configure(
        const CartesianConfig & config,
        const std::string & model_urdf_path,
        const std::string & dynamics_param_path,
        const std::vector<std::string> & joint_names,
        std::string & error);

    // 两种运动共用同一模型的关节范围和逐轴速度上限。
    JointLimits joint_limits() const
    {
        JointLimits limits;
        limits.lower_limit = lower_limit_;
        limits.upper_limit = upper_limit_;
        limits.max_velocity = max_velocity_;
        return limits;
    }

    void enter(const MotionState & state);
    void exit();

    bool update(
        const MotionState & state,
        const CartesianTarget & target,
        double dt,
        MotionOutput & output);

private:
    ArmModel pinocchio_model_;
    CartesianConfig config_{};
    std::array<double, arm_reference::joint_count> lower_limit_{};
    std::array<double, arm_reference::joint_count> upper_limit_{};
    std::array<double, arm_reference::joint_count> soft_lower_limit_{};
    std::array<double, arm_reference::joint_count> soft_upper_limit_{};
    std::array<double, arm_reference::joint_count> max_velocity_{};

    // 跨控制周期传递的参考状态
    arm_model::JointVector q_ref_;
    pinocchio::SE3 target_pose_;

    bool pose_ready_{false};
    bool configured_{false};
};

}  // namespace engibot_controller

#endif  // ARM_MOTION_CONTROLLER__CARTESIAN_MOTION_HPP_
