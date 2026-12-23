#include "arm_dynamics/arm_model.hpp"

#include <cmath>
#include <exception>
#include <utility>
#include <algorithm>

#include <yaml-cpp/yaml.h>

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>


namespace engibot_controller
{

ArmModel::ArmModel() = default;
ArmModel::~ArmModel() = default;

bool ArmModel::initialize(
    const std::string & model_urdf_path,
    const std::string & dynamics_param_path,
    const std::vector<std::string> & joint_names,
    std::string & error)
{
    initialized_ = false;
    data_.reset();
    error.clear();
    if (joint_names.size() != kDof) {
        error = "预期恰好六个关节名";
        return false;
    }
    joint_params_ = {};

    try {
        const YAML::Node dynamics_params = YAML::LoadFile(dynamics_param_path);
        if (!dynamics_params["parameter_frame"] ||
            dynamics_params["parameter_frame"].as<std::string>() != "urdf_link")
        {
            error = "动力学参数必须声明 parameter_frame: urdf_link";
            return false;
        }
        const YAML::Node dynamics_joints = dynamics_params["joints"];
        if (!dynamics_joints.IsMap() || dynamics_joints.size() != kDof) {
            error = "预期六个关节的动力学参数";
            return false;
        }

        // 连杆惯性来自 URDF，YAML 只提供关节执行器与摩擦参数。
        pinocchio::Model model;
        pinocchio::urdf::buildModel(model_urdf_path, model);
        model.gravity.linear() = Eigen::Vector3d(0.0, 0.0, -9.81);
        model.gravity.angular().setZero();
        auto parent_frame = model.getFrameId("base_link", pinocchio::BODY);
        if (model.nq != static_cast<int>(kDof) || model.nv != static_cast<int>(kDof) ||
            model.njoints != static_cast<int>(kDof + 1) || parent_frame >= model.frames.size() ||
            model.frames[parent_frame].parentJoint != 0) {
            error = "预期固定的 base_link 和六个标量机械臂关节";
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
                error = "机械臂 URDF 关节/连杆坐标系或关节顺序不匹配：" + joint_name;
                return false;
            }
            parent_frame = frame_id;

            const auto & inertia = model.inertias[joint_id];
            if (!(inertia.mass() > 0.0) || !std::isfinite(inertia.mass()) ||
                !inertia.lever().allFinite() || !inertia.inertia().matrix().allFinite()) {
                error = "URDF 惯量参数无效：" + link_name;
                return false;
            }

            joint_params_[i].lower_limit = model.lowerPositionLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].upper_limit = model.upperPositionLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].max_velocity = model.upperVelocityLimit[static_cast<Eigen::Index>(i)];
            joint_params_[i].max_effort = model.upperEffortLimit[static_cast<Eigen::Index>(i)];
            const YAML::Node actuator = dynamics_joints[joint_name];
            if (!actuator || !actuator.IsMap()) {
                error = "缺少执行器参数：" + joint_name;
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
                error = "执行器参数非有限值：" + joint_name;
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
        error = "加载机械臂动力学失败：" + std::string(exception.what());
        return false;
    }
}

bool ArmModel::compute_gravity(
    const arm_model::JointVector & q, arm_model::JointVector & gravity)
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

bool ArmModel::compute_rnea(
    const arm_model::JointVector & q, const arm_model::JointVector & dq,
    const arm_model::JointVector & ddq, arm_model::JointVector & tau)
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

bool ArmModel::compute_forward_dynamics(
    const arm_model::JointVector & q, const arm_model::JointVector & dq,
    const arm_model::JointVector & tau, arm_model::JointVector & ddq)
{
    ddq.setZero();
    if (!initialized_ || !data_ || !q.allFinite() || !dq.allFinite() || !tau.allFinite()) {
        return false;
    }
    try {
        pinocchio::aba(model_, *data_, q, dq, tau);
        ddq = data_->ddq;
        if (!ddq.allFinite()) {
            ddq.setZero();
            return false;
        }
        return true;
    } catch (...) {
        ddq.setZero();
        return false;
    }
}

bool ArmModel::compute_friction(
    const arm_model::JointVector & dq, arm_model::JointVector & tau_f,
    const double velocity_deadband)
{
    tau_f.setZero();
    if (!initialized_ || !dq.allFinite() || !std::isfinite(velocity_deadband)) {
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
    if (!tau_f.allFinite()) {
        tau_f.setZero();
        return false;
    }
    return true;
}

bool ArmModel::compute_fk(
    const arm_model::JointVector & q, const std::string & frame_name,
    pinocchio::SE3 & pose)
{
    pose = pinocchio::SE3::Identity();
    if (!initialized_ || !data_ || !q.allFinite()) {
        return false;
    }
    try {
        if (!model_.existFrame(frame_name)) {
            return false;
        }
        pinocchio::forwardKinematics(model_, *data_, q);
        pinocchio::updateFramePlacements(model_, *data_);
        const auto frame_id = model_.getFrameId(frame_name);
        const auto & result = data_->oMf[frame_id];
        if (!result.translation().allFinite() || !result.rotation().allFinite()) {
            return false;
        }
        pose = result;
        return true;
    } catch (...) {
        pose = pinocchio::SE3::Identity();
        return false;
    }
}

bool ArmModel::compute_spatial_jacobian(
    const arm_model::JointVector & q, const std::string & frame_name,
    arm_model::Jacobian & J_spatial)
{
    J_spatial.setZero();
    if (!initialized_ || !data_ || !q.allFinite()) {
        return false;
    }
    try {
        if (!model_.existFrame(frame_name)) {
            return false;
        }
        pinocchio::computeJointJacobians(model_, *data_, q);
        pinocchio::updateFramePlacements(model_, *data_);
        const auto frame_id = model_.getFrameId(frame_name);
        arm_model::Jacobian J = arm_model::Jacobian::Zero();
        pinocchio::getFrameJacobian(model_, *data_, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, J);
        if (!J.allFinite()) {
            return false;
        }
        J_spatial = J;
        return true;
    } catch (...) {
        J_spatial.setZero();
        return false;
    }
}

}  // namespace engibot_controller
