#ifndef ARM_DYNAMICS__ARM_MODEL_HPP_
#define ARM_DYNAMICS__ARM_MODEL_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pinocchio/multibody.hpp>
#include <pinocchio/spatial.hpp>

#include "engibot_control/dynamics/dynamics_base.hpp"
#include "engibot_control/kinematics/kinematics_base.hpp"

namespace engibot_arm_controller
{

struct ArmJointDynamicParams
{
    double armature{0.0};             // 折算到关节的附加转动惯量
    double fv{0.0};                   // 黏性摩擦系数
    double fc{0.0};                   // 库仑摩擦系数
    double fo{0.0};                   // 恒定力矩偏置
    double lower_limit{-3.1416};
    double upper_limit{3.1416};
    double max_velocity{6.28};
    double max_effort{50.0};
};

inline constexpr std::size_t arm_model_dof = 6;
using JointVector = Eigen::Matrix<double, arm_model_dof, 1>;
using Jacobian = Eigen::Matrix<double, 6, arm_model_dof>;
using Twist = Eigen::Matrix<double, 6, 1>;
using Kinematics = engibot_control::KinematicsBase<
    JointVector, pinocchio::SE3, Jacobian>;
using Dynamics = engibot_control::DynamicsBase<JointVector>;

// 连杆惯性全部来自 URDF，只有关节参数（折算惯量与摩擦）来自 YAML。
class ArmModel : public Kinematics, public Dynamics
{
public:
    static constexpr std::size_t kDof = arm_model_dof;

    ArmModel();
    ~ArmModel() override;

    ArmModel(const ArmModel &) = delete;
    ArmModel & operator=(const ArmModel &) = delete;

    bool initialize(
        const std::string & model_urdf_path,
        const std::string & dynamics_param_path,
        const std::vector<std::string> & joint_names,
        std::string & error);

    // 计算广义重力矩 g(q)。
    bool compute_gravity(const JointVector & q, JointVector & gravity) override;

    // 递归牛顿–欧拉逆动力学，tau = RNEA(q, dq, ddq)，包含 armature 与重力，不含独立摩擦项。
    bool compute_rnea(
        const JointVector & q, const JointVector & dq,
        const JointVector & ddq, JointVector & tau) override;

    // 正动力学：由 q、dq、tau 解出 ddq，与 compute_rnea 互逆，包含 armature 与重力且不含独立摩擦项。
    bool compute_forward_dynamics(
        const JointVector & q, const JointVector & dq,
        const JointVector & tau, JointVector & ddq) override;

    // 计算关节摩擦向量 tau_f = fv * dq + fc * tanh(dq / velocity_deadband) + fo。
    bool compute_friction(
        const JointVector & dq, JointVector & tau_f,
        double velocity_deadband = 1.0e-4) override;

    // 正运动学：返回指定连杆坐标系在基座坐标系下的位姿（SE3 含平移与旋转）。
    bool compute_fk(
        const JointVector & q, const std::string & frame_name,
        pinocchio::SE3 & pose) override;

    // 根据当前关节位置 q 计算空间雅可比 J，满足 V = J(q) * dq。
    // 采用 Pinocchio 的 LOCAL_WORLD_ALIGNED 参考系：参考点位于末端坐标系原点，
    // 轴向与基座/世界坐标系对齐；V 的前三维为线速度、后三维为角速度，
    // 可直接与末端原点平移误差和世界系 log3 姿态误差配对。
    // 外部用 engibot_control/kinematics/inverse/dls_ik.hpp 根据期望 V 求 dq。
    bool compute_spatial_jacobian(
        const JointVector & q, const std::string & frame_name,
        Jacobian & J_spatial) override;

    bool initialized() const
    {
        return initialized_;
    }
    const pinocchio::Model & get_model() const
    {
        return model_;
    }
    const std::array<ArmJointDynamicParams, kDof> & get_joint_params() const
    {
        return joint_params_;
    }

private:
    pinocchio::Model model_;
    std::unique_ptr<pinocchio::Data> data_;
    std::array<ArmJointDynamicParams, kDof> joint_params_{};
    bool initialized_{false};
};

}  // namespace engibot_arm_controller

#endif  // ARM_DYNAMICS__ARM_MODEL_HPP_
