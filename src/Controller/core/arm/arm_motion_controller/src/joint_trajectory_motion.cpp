#include "arm_motion_controller/joint_trajectory_motion.hpp"

#include <algorithm>
#include <cmath>

namespace engibot_controller
{

bool JointTrajectoryMotion::configure(const JointLimits & limits)
{
    reset();
    configured_ = validate_motion_limits(limits, limits_);
    return configured_;
}

void JointTrajectoryMotion::reset()
{
    state_ = State::Idle;
    goal_ = {};
    elapsed_s_ = 0.0;
}

void JointTrajectoryMotion::enter(const MotionState & state)
{
    reset();
    if (!configured_ || !within_joint_limits(limits_, state.position)) {
        return;
    }
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!std::isfinite(state.velocity[i]) ||
            std::abs(state.velocity[i]) > limits_.max_velocity[i]) {
            return;
        }
        reference_[i] = {state.position[i], state.velocity[i], 0.0};
    }
    state_ = State::Ready;
}

void JointTrajectoryMotion::exit()
{
    reset();
}

bool JointTrajectoryMotion::update(
    const MotionState & state, const JointTrajectoryTarget & target,
    double dt, MotionOutput & output)
{
    output = {};
    if (!configured_ || state_ == State::Idle || !std::isfinite(dt) || dt <= 0.0 ||
        !within_joint_limits(limits_, state.position)) {
        return false;
    }

    if (!target.valid || !std::isfinite(target.duration_s) || target.duration_s <= 0.0 ||
        !within_joint_limits(limits_, target.position) || target.stamp_ns < goal_.stamp_ns) {
        return false;
    }
    // 连续跟随时，若执行臂已落后超过一段可达行程，禁止继续累积位置误差。
    if (target.stamp_ns != 0) {
        for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
            if (std::abs(target.position[i] - state.position[i]) >
                limits_.max_velocity[i] * target.duration_s) {
                return false;
            }
        }
    }
    const bool changed = target.position != goal_.position ||
        target.velocity != goal_.velocity || target.duration_s != goal_.duration_s;
    if (state_ == State::Running && target.stamp_ns != 0 &&
        target.stamp_ns == goal_.stamp_ns && changed) {
        return false;
    }

    if (state_ == State::Ready || changed) {
        // 只在六轴全部满足整段限值后提交，不缩放目标，也不按反馈逐帧重置。
        std::array<engibot_control::QuinticTrajectory, arm_reference::joint_count> next{};
        for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
            const engibot_control::TrajectoryPoint end{
                target.position[i], target.velocity[i], 0.0};
            if (!next[i].set_trajectory(reference_[i], end, target.duration_s) ||
                !next[i].within_limits(
                    limits_.lower_limit[i], limits_.upper_limit[i], limits_.max_velocity[i])) {
                return false;
            }
        }
        quintic_ = next;
        elapsed_s_ = 0.0;
        state_ = State::Running;
    } else if (elapsed_s_ >= goal_.duration_s) {
        // 非零速度端点只输出一次。没有后续段时由上层切换到实测锁姿。
        for (const double velocity : goal_.velocity) {
            if (velocity != 0.0) {
                return false;
            }
        }
    }
    goal_ = target;
    elapsed_s_ = std::min(elapsed_s_ + dt, goal_.duration_s);
    auto sample = reference_;
    for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
        if (!quintic_[i].sample(elapsed_s_, sample[i]) ||
            std::abs(sample[i].velocity) > limits_.max_velocity[i]) {
            return false;
        }
        output.position[i] = sample[i].position;
        output.velocity[i] = sample[i].velocity;
    }
    if (!within_joint_limits(limits_, output.position)) {
        return false;
    }
    reference_ = sample;
    output.valid = true;
    output.status = MotionStatus::Running;
    return true;
}

}  // namespace engibot_controller
