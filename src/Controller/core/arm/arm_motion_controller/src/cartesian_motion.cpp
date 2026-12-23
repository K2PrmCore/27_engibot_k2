#include "arm_motion_controller/cartesian_motion.hpp"

#include "engibot_control/kinematics/inverse/dls_ik.hpp"

#include <pinocchio/spatial.hpp>

#include <algorithm>
#include <cmath>

namespace engibot_controller
{

static_assert(arm_reference::joint_count == ArmModel::kDof, "机械臂关节数必须与动力学模型自由度一致");

bool CartesianMotion::configure(
    const CartesianConfig & config,
    const std::string & model_urdf_path,
    const std::string & dynamics_param_path,
    const std::vector<std::string> & joint_names,
    std::string & error)
{
    configured_ = false;
    pose_ready_ = false;

    if (config.tip_link.empty() ||
        !std::isfinite(config.dls_lambda) || config.dls_lambda < 0.0 ||
        !std::isfinite(config.position_gain) || config.position_gain < 0.0 ||
        !std::isfinite(config.rotation_gain) || config.rotation_gain < 0.0 ||
        !std::isfinite(config.soft_limit_margin) || config.soft_limit_margin < 0.0) {
        error = "笛卡尔末端连杆、增益、阻尼或软限位裕量无效";
        return false;
    }

    if (!pinocchio_model_.initialize(
        model_urdf_path,
        dynamics_param_path,
        joint_names,
        error))
    {
        return false;
    }
    if (!pinocchio_model_.get_model().existFrame(config.tip_link)) {
        error = "机械臂模型中缺少笛卡尔末端坐标系：" + config.tip_link;
        return false;
    }

    const auto & params = pinocchio_model_.get_joint_params();
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(params[i].lower_limit) ||
            !std::isfinite(params[i].upper_limit) ||
            params[i].lower_limit >= params[i].upper_limit ||
            !std::isfinite(params[i].max_velocity) || params[i].max_velocity <= 0.0 ||
            !std::isfinite(config.joint_velocity_limit[i]) ||
            config.joint_velocity_limit[i] <= 0.0) {
            error = "笛卡尔运动的关节限位或速度限值无效";
            return false;
        }
        const double soft_lower = params[i].lower_limit + config.soft_limit_margin;
        const double soft_upper = params[i].upper_limit - config.soft_limit_margin;
        if (soft_lower >= soft_upper) {
            error = "软限位裕量导致笛卡尔关节可用范围为空";
            return false;
        }
        lower_limit_[i] = params[i].lower_limit;
        upper_limit_[i] = params[i].upper_limit;
        soft_lower_limit_[i] = soft_lower;
        soft_upper_limit_[i] = soft_upper;
        max_velocity_[i] =
            std::min(params[i].max_velocity, config.joint_velocity_limit[i]);
    }

    config_ = config;
    configured_ = true;
    return true;
}

void CartesianMotion::enter(const MotionState & state)
{
    pose_ready_ = false;
    if (!configured_) {
        return;
    }

    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(state.position[i])) {
            return;
        }
        q_ref_[static_cast<Eigen::Index>(i)] = state.position[i];
    }

    arm_model::Kinematics & kinematics = pinocchio_model_;
    pose_ready_ =
        kinematics.compute_fk(q_ref_, config_.tip_link, target_pose_);
}

void CartesianMotion::exit()
{
    pose_ready_ = false;
}

bool CartesianMotion::update(
    const MotionState & state,
    const CartesianTarget & target,
    double dt,
    MotionOutput & output)
{
    output = MotionOutput{};
    if (!configured_ || !pose_ready_ ||
        !target.valid || !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }

    arm_model::Twist twist_input;
    twist_input <<
        target.linear_velocity[0],
        target.linear_velocity[1],
        target.linear_velocity[2],
        target.angular_velocity[0],
        target.angular_velocity[1],
        target.angular_velocity[2];
    if (!twist_input.allFinite()) {
        return false;
    }

    arm_model::JointVector q_cur;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(state.position[i])) {
            return false;
        }
        q_cur[static_cast<Eigen::Index>(i)] = state.position[i];
    }

    pinocchio::SE3 requested_pose = target_pose_;
    requested_pose.translation() += twist_input.head<3>() * dt;
    const Eigen::Vector3d angular_velocity = twist_input.tail<3>();
    requested_pose.rotation() =
        pinocchio::exp3(angular_velocity * dt) * requested_pose.rotation();

    arm_model::Kinematics & kinematics = pinocchio_model_;
    pinocchio::SE3 current_pose = pinocchio::SE3::Identity();
    if (!kinematics.compute_fk(q_cur, config_.tip_link, current_pose)) {
        return false;
    }

    const Eigen::Vector3d position_error =
        requested_pose.translation() - current_pose.translation();
    const Eigen::Vector3d rotation_error = pinocchio::log3(
        requested_pose.rotation() * current_pose.rotation().transpose());

    arm_model::Twist target_twist;
    target_twist.head<3>() =
        twist_input.head<3>() + config_.position_gain * position_error;
    target_twist.tail<3>() =
        twist_input.tail<3>() + config_.rotation_gain * rotation_error;

    arm_model::Jacobian jacobian =
        arm_model::Jacobian::Zero();
    if (!kinematics.compute_spatial_jacobian(
            q_cur, config_.tip_link, jacobian)) {
        return false;
    }

    arm_model::JointVector dq_ref = arm_model::JointVector::Zero();
    if (!engibot_control::solve_dls_ik(
            jacobian, target_twist, config_.dls_lambda, dq_ref)) {
        return false;
    }

    arm_model::JointVector q_next = arm_model::JointVector::Zero();
    std::array<double, arm_reference::joint_count> dq_applied{};
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        const double previous = q_ref_[index];
        const double q_min = soft_lower_limit_[i];
        const double q_max = soft_upper_limit_[i];
        const double max_velocity = max_velocity_[i];
        double velocity_min = -max_velocity;
        double velocity_max = max_velocity;
        if (previous < q_min) {
            velocity_min = 0.0;
        } else {
            velocity_min = std::max(velocity_min, (q_min - previous) / dt);
        }
        if (previous > q_max) {
            velocity_max = 0.0;
        } else {
            velocity_max = std::min(velocity_max, (q_max - previous) / dt);
        }
        if (velocity_min > velocity_max) {
            return false;
        }
        const double bounded = std::clamp(dq_ref[index], velocity_min, velocity_max);
        const double next = std::clamp(
            previous + bounded * dt, lower_limit_[i], upper_limit_[i]);
        q_next[index] = next;
        dq_applied[i] = (next - previous) / dt;
    }

    pinocchio::SE3 next_pose = pinocchio::SE3::Identity();
    if (!kinematics.compute_fk(q_next, config_.tip_link, next_pose)) {
        return false;
    }
    q_ref_ = q_next;
    target_pose_ = next_pose;

    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        output.position[i] = q_ref_[index];
        output.velocity[i] = dq_applied[i];
    }
    output.valid = true;
    output.status = MotionStatus::Running;
    return true;
}

}  // namespace engibot_controller
