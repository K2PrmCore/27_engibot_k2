#include "arm_motion_controller/strategies/cartesian_strategy.hpp"

#include <pinocchio/spatial/explog.hpp>

#include <cmath>
#include <algorithm>

namespace engibot_arm_controller{

bool CartesianStrategy::configure(
    const CartesianConfig & config,
    const std::string & model_urdf_path,
    const std::string & dynamic_param_path,
    const std::vector<std::string> & joint_names,
    std::string & error)
{
    dynamic_model_ready_ = false;

    if (!pinocchio_model_.initialize(
        model_urdf_path,
        dynamic_param_path,
        joint_names,
        error)) 
    {
        return false;
    }

    dynamic_model_ready_ = true;
    config_ = config;

    return true;
};

void CartesianStrategy::onEnter(
    const MotionState & state,
    const rclcpp::Time & now)
{
    (void)now;
    first_target_pose_ref_ready_ = false;
    if (!dynamic_model_ready_){
        return;
    }

    // 把当前实际关节位置作为起始关节参考
    for (std::size_t i = 0; i < MotionDof; ++i) {
        if (!std::isfinite(state.position[i])) {
            return;
        }

        q_ref_[static_cast<Eigen::Index>(i)] = state.position[i];
    }

    // 根据当前关节参考计算初始末端位姿
    first_target_pose_ref_ready_ =
        pinocchio_model_.compute_fk(q_ref_, config_.tip_link, target_pose_);
};

bool CartesianStrategy::update(
    const MotionState & state,
    const MotionTarget & target,
    const rclcpp::Time & now,
    double dt,
    MotionOutput& output)
{
    //configure
    Eigen::Matrix<double, 6, 1> twist_input;
    const auto & cartesian_target = target.cartesiantarget;
    twist_input <<
        cartesian_target.linear_velocity[0],
        cartesian_target.linear_velocity[1],
        cartesian_target.linear_velocity[2],
        cartesian_target.angular_velocity[0],
        cartesian_target.angular_velocity[1],
        cartesian_target.angular_velocity[2];
    
    output = MotionOutput{};
    if (!first_target_pose_ref_ready_ ||
        !cartesian_target.valid ||
        !std::isfinite(dt) ||
        dt <= 0.0 ||
        !twist_input.allFinite())
    {
        return false;
    }

    //compute
    //target_pose_ + twist_input 积分 update taget_pose_
    pinocchio::SE3 requested_pose = target_pose_;
    requested_pose.translation() += twist_input.head<3>() * dt;

    const Eigen::Vector3d angular_velocity = twist_input.tail<3>();
    requested_pose.rotation() =
        pinocchio::exp3(angular_velocity * dt) *
        requested_pose.rotation();

    //compute pose_err = target_pose_ - cur_pose
    ArmDynamicsModel::JointVector q_cur;
    for (std::size_t i = 0; i < MotionDof; ++i) {
        if (!std::isfinite(state.position[i])) {
            return false;
        }

        q_cur[static_cast<Eigen::Index>(i)] =
            state.position[i];
    }

    pinocchio::SE3 current_pose = pinocchio::SE3::Identity();
    if (!pinocchio_model_.compute_fk(
            q_cur,
            config_.tip_link,
            current_pose))
    {
        return false;
    }

    const Eigen::Vector3d position_error = requested_pose.translation() - current_pose.translation();
    const Eigen::Vector3d rotation_error = pinocchio::log3(
                                                requested_pose.rotation() *
                                                current_pose.rotation().transpose());

    //target_twist = twist_input + K * pose_err
    Eigen::Matrix<double, 6, 1> target_twist;

    target_twist.head<3>() =
        twist_input.head<3>() +
        config_.position_gain * position_error;

    target_twist.tail<3>() =
        twist_input.tail<3>() +
        config_.rotation_gain * rotation_error;

    //由target_twist = J(q) * dq and J(q) to compute dq_ref
    ArmDynamicsModel::JacobianMatrix jacobian =
        ArmDynamicsModel::JacobianMatrix::Zero();

    if (!pinocchio_model_.compute_spatial_jacobian(
            q_cur,
            config_.tip_link,
            jacobian))
    {
        return false;
    }

    ArmDynamicsModel::JointVector dq_ref =
        ArmDynamicsModel::JointVector::Zero();

    if (!pinocchio_model_.solve_dls_ik(
            jacobian,
            target_twist,
            config_.dls_lambda,
            dq_ref))
    {
        return false;
    }

    for (std::size_t i = 0; i < MotionDof; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        const double max_velocity_hw = config_.joint_velocity_limit[i];

        auto max_q_limit = config_.soft_limit_margin - q_ref_[index];
        const double max_velocity_soft_limit = max_q_limit / dt;

        const double max_velocity = std::min(max_velocity_hw, max_velocity_soft_limit);

        dq_ref[index] = std::clamp(
            dq_ref[index],
            -max_velocity,
            max_velocity);

    }

    //q soft limit to dq limit


    //q_ref = last_q_ref + dq_ref * dt
    q_ref_ += dq_ref * dt;

    //output
    for (std::size_t i = 0; i < MotionDof; ++i) {
        const auto index = static_cast<Eigen::Index>(i);

        output.position[i] = q_ref_[index];
        output.velocity[i] = dq_ref[index];
    }

    target_pose_ = requested_pose;
    output.valid = true;
    output.status = MotionStatus::Running;
    return true;
}



}