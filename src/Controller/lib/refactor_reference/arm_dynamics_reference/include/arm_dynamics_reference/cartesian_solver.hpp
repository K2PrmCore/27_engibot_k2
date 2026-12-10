#ifndef ARM_DYNAMICS_REFERENCE_CARTESIAN_SOLVER_HPP_
#define ARM_DYNAMICS_REFERENCE_CARTESIAN_SOLVER_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pinocchio/multibody.hpp>
#include <pinocchio/spatial.hpp>

namespace engibot_arm_controller
{

struct ArmJointDynamicParams
{
  double armature{0.0};             //折算到关节的附加转动惯量
  double fv{0.0};                   //黏性摩擦系数
  double fc{0.0};                   //库仑摩擦系数
  double fo{0.0};                   //恒定力矩偏置
  double lower_limit{-3.1416};
  double upper_limit{3.1416};
  double max_velocity{6.28};
  double max_effort{50.0};
};

class ArmDynamicsModel
{
public:
    static constexpr std::size_t kDof = 6;
    using JointVector = Eigen::Matrix<double, kDof, 1>;
    using JacobianMatrix = Eigen::Matrix<double, 6, kDof>;

    ArmDynamicsModel();
    ~ArmDynamicsModel();

    ArmDynamicsModel(const ArmDynamicsModel &) = delete;
    ArmDynamicsModel & operator=(const ArmDynamicsModel &) = delete;

    // Parses the SW arm URDF, then overlays identified inertias in URDF link
    // frames and identified actuator/friction parameters.
    bool initialize(
        const std::string & model_urdf_path,
        const std::string & identified_parameters_path,
        const std::vector<std::string> & joint_names,
        std::string & error);

    // q: measured joint angles [rad] in model order.
    // gravity: generalized gravity torques [N m], zero on failure.
    // Data is reused by the caller's control thread after initialize().
    bool compute_gravity(const JointVector & q, JointVector & gravity);

    // Computes Inverse Dynamics (RNEA): tau = RNEA(q, dq, ddq).
    //递归牛顿—欧拉 in q dq ddq -> tau
    bool compute_rnea(
        const JointVector & q, const JointVector & dq,
        const JointVector & ddq, JointVector & tau);

    // Computes joint friction vector: tau_f = fv * dq + fc * tanh(dq / v_deadband) + fo.
    //摩擦模型力矩
    bool compute_friction(
        const JointVector & dq, JointVector & tau_f,
        double velocity_deadband = 1.0e-4);

    // Computes Forward Kinematics for a given link frame (expressed in base_link coordinates).
    //FK 正运动学解算 in six axis q -> out 末端pose
    //pose 使用 SE3 表示，包含平移向量和旋转矩阵
    bool compute_fk(
        const JointVector & q, const std::string & frame_name,
        pinocchio::SE3 & pose);

    //根据当前关节位置 q 计算雅可比 J，满足 V = J(q) * dq
    //V 为三维线速度和三维角速度；dq 为六轴关节角速度
    //外部使用 DLS，根据期望 V 求解目标 dq
    bool compute_spatial_jacobian(
        const JointVector & q, const std::string & frame_name,
        JacobianMatrix & J_spatial);

    bool solve_dls_ik(
        const JacobianMatrix & J, const Eigen::Matrix<double, 6, 1> & V_cmd,
        const double lambda, JointVector & dq_out);

    bool initialized() const 
        { return initialized_; }
    const pinocchio::Model & get_model() const
        { return model_; }
    const std::array<ArmJointDynamicParams, kDof> & get_joint_params() const
        { return joint_params_; }
 
private:
    pinocchio::Model model_;
    std::unique_ptr<pinocchio::Data> data_;
    std::array<ArmJointDynamicParams, kDof> joint_params_{};
    std::vector<std::string> joint_names_{};
    bool initialized_{false};
};

}  // namespace engibot_arm_controller

#endif  // ARM_DYNAMICS_REFERENCE_CARTESIAN_SOLVER_HPP_