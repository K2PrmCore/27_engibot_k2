#include "arm_dynamics/cartesian_solver.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <utility>
#include <algorithm>

#include <yaml-cpp/yaml.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Cholesky>

namespace engibot_arm_controller
{

namespace
{

struct LinkParameters
{
    double mass{0.0};
    Eigen::Vector3d first_moment{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d inertia_origin{Eigen::Matrix3d::Zero()};
};

template<typename Derived>
bool finite_matrix(const Eigen::MatrixBase<Derived> & value)
{
    return value.allFinite();
}

}  // namespace

ArmDynamicsModel::ArmDynamicsModel() = default;
ArmDynamicsModel::~ArmDynamicsModel() = default;

bool ArmDynamicsModel::initialize(
    const std::string & model_urdf_path,
    const std::string & identified_parameters_path,
    const std::vector<std::string> & joint_names,
    std::string & error)
{
    initialized_ = false;
    data_.reset();
    error.clear();
    if (joint_names.size() != kDof) {
        error = "expected exactly six joint names";
        return false;
    }
    joint_params_ = {};

    try {
        const YAML::Node identified = YAML::LoadFile(identified_parameters_path);
        if (!identified["parameter_frame"] ||
            identified["parameter_frame"].as<std::string>() != "urdf_link")
        {
            error = "identified parameters must declare parameter_frame: urdf_link";
            return false;
        }
        const YAML::Node identified_links = identified["links"];
        const YAML::Node identified_joints = identified["joints"];
        if (!identified_links.IsMap() || !identified_joints.IsMap() ||
            identified_links.size() != kDof || identified_joints.size() != kDof) {
            error = "expected identified parameters for six links and six joints";
            return false;
        }

        pinocchio::Model model;
        pinocchio::urdf::buildModel(model_urdf_path, model);
        model.gravity.linear() = Eigen::Vector3d(0.0, 0.0, -9.81);
        model.gravity.angular().setZero();
        auto parent_frame = model.getFrameId("base_link", pinocchio::BODY);
        if (model.nq != static_cast<int>(kDof) || model.nv != static_cast<int>(kDof) ||
            model.njoints != static_cast<int>(kDof + 1) || parent_frame >= model.frames.size() ||
            model.frames[parent_frame].parentJoint != 0) {
            error = "expected a fixed base_link and six scalar arm joints";
            return false;
        }

        for (std::size_t i = 0; i < kDof; ++i) {
            const auto axis = std::to_string(i + 1);
            const std::string & joint_name = joint_names[i];
            const std::string link_name = "link_" + axis;
            const auto joint_id = model.getJointId(joint_name);
            const auto joint_frame = model.getFrameId(joint_name, pinocchio::JOINT);
            const auto frame_id = model.getFrameId(link_name, pinocchio::BODY);
            if (joint_name != "joint_" + axis || joint_id != i + 1 ||
                joint_frame >= model.frames.size() || frame_id >= model.frames.size() ||
                model.joints[joint_id].nq() != 1 || model.joints[joint_id].nv() != 1 ||
                model.joints[joint_id].idx_q() != static_cast<int>(i) ||
                model.joints[joint_id].idx_v() != static_cast<int>(i) ||
                model.parents[joint_id] != i || model.frames[joint_frame].parentFrame != parent_frame ||
                model.frames[frame_id].parentFrame != joint_frame ||
                model.frames[frame_id].parentJoint != joint_id ||
                !model.frames[frame_id].placement.rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-10) ||
                !model.frames[frame_id].placement.translation().isZero(1e-10)) {
                error = "arm URDF joint/link frame or joint order mismatch at " + joint_name;
                return false;
            }
            parent_frame = frame_id;

            const YAML::Node link = identified_links[link_name];
            if (!link || !link["mass"] || !link["first_moment"] ||
                link["first_moment"].size() != 3U || !link["inertia_origin"] ||
                link["inertia_origin"].size() != 3U)
            {
                error = "missing or malformed identified inertia for " + link_name;
                return false;
            }
            LinkParameters params;
            params.mass = link["mass"].as<double>();
            for (std::size_t row = 0; row < 3U; ++row) {
                params.first_moment(static_cast<Eigen::Index>(row)) =
                    link["first_moment"][row].as<double>();
                if (!link["inertia_origin"][row] || link["inertia_origin"][row].size() != 3U) {
                    error = "invalid inertia_origin dimensions for " + link_name;
                    return false;
                }
                for (std::size_t column = 0; column < 3U; ++column) {
                    params.inertia_origin(
                        static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                        link["inertia_origin"][row][column].as<double>();
                }
            }
            if (!std::isfinite(params.mass) || params.mass <= 0.0 ||
                !finite_matrix(params.first_moment) || !finite_matrix(params.inertia_origin))
            {
                error = "non-finite or non-positive inertia for " + link_name;
                return false;
            }
            const Eigen::Vector3d com = params.first_moment / params.mass;
            const Eigen::Matrix3d inertia_com = params.inertia_origin - params.mass *
                (com.squaredNorm() * Eigen::Matrix3d::Identity() - com * com.transpose());
            if (!finite_matrix(com) || !finite_matrix(inertia_com)) {
                error = "inertia conversion produced non-finite values for " + link_name;
                return false;
            }
            // The URDF child-link frame is the Pinocchio body frame, checked above.
            model.inertias[joint_id] = pinocchio::Inertia(params.mass, com, inertia_com);

            joint_params_[i].lower_limit = model.lowerPositionLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].upper_limit = model.upperPositionLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].max_velocity = model.upperVelocityLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].max_effort = model.upperEffortLimit[static_cast<Eigen::Index>(i)];
            const YAML::Node actuator = identified_joints[joint_name];
            if (!actuator || !actuator.IsMap()) {
                error = "missing actuator parameters for " + joint_name;
                return false;
            }
            joint_params_[i].armature = actuator["armature"].as<double>();
            joint_params_[i].fv = actuator["fv"].as<double>();
            joint_params_[i].fc = actuator["fc"].as<double>();
            joint_params_[i].fo = actuator["fo"].as<double>();
            if (!std::isfinite(joint_params_[i].armature) ||
                !std::isfinite(joint_params_[i].fv) || !std::isfinite(joint_params_[i].fc) ||
                !std::isfinite(joint_params_[i].fo))
            {
                error = "non-finite actuator parameters for " + joint_name;
                return false;
            }
            model.armature[static_cast<Eigen::Index>(i)] = joint_params_[i].armature;
        }
        model_ = std::move(model);
        data_ = std::make_unique<pinocchio::Data>(model_);
        initialized_ = true;
        return true;
    }
    catch (const std::exception & exception) {
        error = "failed to load arm dynamics: " + std::string(exception.what());
        return false;
    }
}

bool ArmDynamicsModel::compute_gravity(
    const JointVector & q, JointVector & gravity)
{
    gravity.setZero();
    if (!initialized_ || !data_ || !q.allFinite()) {
        return false;
    }
    try {
        pinocchio::computeGeneralizedGravity(model_, *data_, q);
        gravity = data_->g;
        if (!gravity.allFinite()) {
            gravity.setZero();
            return false;
        }
        return true;
    } catch (...) {
        gravity.setZero();
        return false;
    }
}

bool ArmDynamicsModel::compute_rnea(
    const JointVector & q, const JointVector & dq,
    const JointVector & ddq, JointVector & tau)
{
    tau.setZero();
    if (!initialized_ || !data_ || !q.allFinite() || !dq.allFinite() || !ddq.allFinite()) {
        return false;
    }
    try {
        pinocchio::rnea(model_, *data_, q, dq, ddq);
        tau = data_->tau;
        if (!tau.allFinite()) {
            tau.setZero();
            return false;
        }
        return true;
    } catch (...) {
        tau.setZero();
        return false;
    }
}

bool ArmDynamicsModel::compute_friction(
    const JointVector & dq, JointVector & tau_f,
    const double velocity_deadband)
{
    tau_f.setZero();
    if (!initialized_ || !dq.allFinite()) {
        return false;
    }
    const double eps = std::max(velocity_deadband, 1.0e-6);
    for (std::size_t i = 0; i < kDof; ++i) {
        const double vel = dq(static_cast<Eigen::Index>(i));
        const double fv = joint_params_[i].fv;
        const double fc = joint_params_[i].fc;
        const double fo = joint_params_[i].fo;
        tau_f(static_cast<Eigen::Index>(i)) = fv * vel + fc * std::tanh(vel / eps) + fo;
    }
    return tau_f.allFinite();
}

bool ArmDynamicsModel::compute_fk(
    const JointVector & q, const std::string & frame_name,
    pinocchio::SE3 & pose)
{
    if (!initialized_ || !data_ || !q.allFinite()) {
        return false;
    }
    try {
        pinocchio::forwardKinematics(model_, *data_, q);
        pinocchio::updateFramePlacements(model_, *data_);
        if (!model_.existFrame(frame_name)) {
            return false;
        }
        const auto frame_id = model_.getFrameId(frame_name);
        pose = data_->oMf[frame_id];
        return true;
    } catch (...) {
        return false;
    }
}

bool ArmDynamicsModel::compute_spatial_jacobian(
    const JointVector & q, const std::string & frame_name,
    JacobianMatrix & J_spatial)
{
    J_spatial.setZero();
    if (!initialized_ || !data_ || !q.allFinite()) {
        return false;
    }
    try {
        pinocchio::computeJointJacobians(model_, *data_, q);
        pinocchio::updateFramePlacements(model_, *data_);
        if (!model_.existFrame(frame_name)) {
            return false;
        }
        const auto frame_id = model_.getFrameId(frame_name);
        pinocchio::Data::Matrix6x J(6, model_.nv);
        J.setZero();
        pinocchio::getFrameJacobian(model_, *data_, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, J);
        J_spatial = J;
        return J_spatial.allFinite();
    } catch (...) {
        J_spatial.setZero();
        return false;
    }
}

bool ArmDynamicsModel::solve_dls_ik(
    const JacobianMatrix & J, const Eigen::Matrix<double, 6, 1> & V_cmd,
    const double lambda, JointVector & dq_out)
{
    dq_out.setZero();
    if (!J.allFinite() || !V_cmd.allFinite() ||
        !std::isfinite(lambda) || lambda < 0.0)
    {
        return false;
    }
    const double lambda_sq = std::max(lambda * lambda, 1.0e-6);
    const Eigen::Matrix<double, 6, 6> A = J * J.transpose() +
        lambda_sq * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::Matrix<double, 6, 1> y = A.ldlt().solve(V_cmd);
    dq_out = J.transpose() * y;
    return dq_out.allFinite();
}

}  // namespace engibot_arm_controller
