#ifndef ARM_SOLVER__ARM_SOLVER_HPP_
#define ARM_SOLVER__ARM_SOLVER_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace engibot_controller::arm_solver
{

inline constexpr std::size_t arm_solver_dof = 6;
using JointVector = Eigen::Matrix<double, arm_solver_dof, 1>;
using Jacobian = Eigen::Matrix<double, 6, arm_solver_dof>;
using Twist = Eigen::Matrix<double, 6, 1>;
using Pose = Eigen::Isometry3d;

}  // namespace engibot_controller::arm_solver

namespace engibot_controller
{

struct ArmJointDynamicParams
{
    double armature{0.0};
    double fv{0.0};
    double fc{0.0};
    double fo{0.0};
    double lower_limit{-3.1416};
    double upper_limit{3.1416};
    double max_velocity{6.28};
    double max_effort{50.0};
};

// 连杆惯性全部来自 URDF，关节执行器与摩擦参数来自 YAML。
// Pinocchio 完全封装于实现文件内部（Pimpl 编译防火墙），头文件仅暴露 Eigen 类型。
class ArmSolver
{
public:
    static constexpr std::size_t kDof = arm_solver::arm_solver_dof;

    ArmSolver();
    ~ArmSolver();

    ArmSolver(const ArmSolver &) = delete;
    ArmSolver & operator=(const ArmSolver &) = delete;

    bool initialize(
        const std::string & model_urdf_path,
        const std::string & dynamics_param_path,
        const std::vector<std::string> & joint_names,
        std::string & error);

    bool compute_gravity(
        const arm_solver::JointVector & q, arm_solver::JointVector & gravity);

    bool compute_rnea(
        const arm_solver::JointVector & q, const arm_solver::JointVector & dq,
        const arm_solver::JointVector & ddq, arm_solver::JointVector & tau);

    bool compute_forward_dynamics(
        const arm_solver::JointVector & q, const arm_solver::JointVector & dq,
        const arm_solver::JointVector & tau, arm_solver::JointVector & ddq);

    bool compute_friction(
        const arm_solver::JointVector & dq, arm_solver::JointVector & tau_f,
        double velocity_deadband = 1.0e-4);

    bool compute_fk(
        const arm_solver::JointVector & q, const std::string & frame_name,
        arm_solver::Pose & pose);

    // 空间雅可比采用 LOCAL_WORLD_ALIGNED 参考系：参考点位于末端坐标系原点，
    // 轴向与基座/世界坐标系对齐。
    bool compute_spatial_jacobian(
        const arm_solver::JointVector & q, const std::string & frame_name,
        arm_solver::Jacobian & J_spatial);

    bool initialized() const noexcept
    {
        return initialized_;
    }

    bool has_frame(const std::string & frame_name) const;

    const std::array<ArmJointDynamicParams, kDof> & get_joint_params() const noexcept
    {
        return joint_params_;
    }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::array<ArmJointDynamicParams, kDof> joint_params_{};
    bool initialized_{false};
};

}  // namespace engibot_controller

#endif  // ARM_SOLVER__ARM_SOLVER_HPP_
