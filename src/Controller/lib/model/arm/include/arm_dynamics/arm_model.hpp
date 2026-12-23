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

namespace engibot_controller::arm_model
{

inline constexpr std::size_t arm_model_dof = 6;
using JointVector = Eigen::Matrix<double, arm_model_dof, 1>;
using Jacobian = Eigen::Matrix<double, 6, arm_model_dof>;
using Twist = Eigen::Matrix<double, 6, 1>;
using Kinematics = engibot_control::KinematicsBase<
    JointVector, pinocchio::SE3, Jacobian>;
using Dynamics = engibot_control::DynamicsBase<JointVector>;

}  // namespace engibot_controller::arm_model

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

// 连杆惯性全部来自 URDF，只有关节参数（折算惯量与摩擦）来自 YAML。
class ArmModel : public arm_model::Kinematics, public arm_model::Dynamics
{
public:
    static constexpr std::size_t kDof = arm_model::arm_model_dof;

    ArmModel();
    ~ArmModel() override;

    ArmModel(const ArmModel &) = delete;
    ArmModel & operator=(const ArmModel &) = delete;

    bool initialize(
        const std::string & model_urdf_path,
        const std::string & dynamics_param_path,
        const std::vector<std::string> & joint_names,
        std::string & error);

    bool compute_gravity(
        const arm_model::JointVector & q, arm_model::JointVector & gravity) override;

    bool compute_rnea(
        const arm_model::JointVector & q, const arm_model::JointVector & dq,
        const arm_model::JointVector & ddq, arm_model::JointVector & tau) override;

    bool compute_forward_dynamics(
        const arm_model::JointVector & q, const arm_model::JointVector & dq,
        const arm_model::JointVector & tau, arm_model::JointVector & ddq) override;

    bool compute_friction(
        const arm_model::JointVector & dq, arm_model::JointVector & tau_f,
        double velocity_deadband = 1.0e-4) override;

    bool compute_fk(
        const arm_model::JointVector & q, const std::string & frame_name,
        pinocchio::SE3 & pose) override;

    bool compute_spatial_jacobian(
        const arm_model::JointVector & q, const std::string & frame_name,
        arm_model::Jacobian & J_spatial) override;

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

}  // namespace engibot_controller

#endif  // ARM_DYNAMICS__ARM_MODEL_HPP_
