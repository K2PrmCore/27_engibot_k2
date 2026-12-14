#include "arm_motion_controller/strategies/follow_strategy.hpp"

#include <algorithm>
#include <cmath>

namespace engibot_arm_controller {

bool FollowStrategy::configure(const ArmFollowConfig & config)
{
    if (!std::isfinite(config.trajectory_duration_s) || config.trajectory_duration_s <= 0.0 ||
        !std::isfinite(config.max_joint_velocity) || config.max_joint_velocity <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < ArmDof; ++i) {
        if (!std::isfinite(config.lower_limit[i]) || !std::isfinite(config.upper_limit[i]) ||
            config.lower_limit[i] >= config.upper_limit[i] ||
            !std::isfinite(config.max_velocity[i]) || config.max_velocity[i] <= 0.0) {
            return false;
        }
    }
    config_ = config;
    for (auto & max_velocity : config_.max_velocity) {
        max_velocity = std::min(max_velocity, config_.max_joint_velocity);
    }
    return true;
}

void FollowStrategy::onEnter(const MotionState & state, const rclcpp::Time &)
{
    position_ = state.position;
    shadow_target_ = state.position;
    velocity_.fill(0.0);
    acceleration_.fill(0.0);
    for (std::size_t i = 0; i < ArmDof; ++i) {
        plan_quintic(i);
    }
}

bool FollowStrategy::update(
    const MotionState & state, const MotionTarget & target,
    const rclcpp::Time &, double dt, MotionOutput & output)
{
    output = {};
    if (!target.follow.valid || !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < ArmDof; ++i) {
        if (!std::isfinite(target.follow.position[i]) || !std::isfinite(state.position[i]) ||
            state.position[i] < config_.lower_limit[i] || state.position[i] > config_.upper_limit[i]) {
            return false;
        }
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        // 有限位的 revolute 关节沿实际区间移动，不跨越正负 π 取捷径。
        const double goal = std::clamp(
            target.follow.position[i], config_.lower_limit[i], config_.upper_limit[i]);
        sample_quintic(i, goal, dt);

        const double max_step = config_.max_velocity[i] * dt;
        const double delta = goal - shadow_target_[i];
        if (delta != 0.0) {
            shadow_target_[i] = std::abs(delta) <= max_step ?
                goal : shadow_target_[i] + std::copysign(max_step, delta);
            plan_quintic(i);
        }
    }

    output.position = position_;
    output.velocity = velocity_;
    output.valid = true;
    output.status = MotionStatus::Running;
    return true;
}

void FollowStrategy::plan_quintic(std::size_t i)
{
    // 以归一化时间 t/T 插值，保持当前位姿、速度和加速度，终点静止。
    const double duration = config_.trajectory_duration_s;
    const double delta = shadow_target_[i] - position_[i];
    const double v = velocity_[i] * duration;
    const double a = acceleration_[i] * duration * duration;
    quintic_[i] = {
        position_[i], v, 0.5 * a,
        10.0 * delta - 6.0 * v - 1.5 * a,
        -15.0 * delta + 8.0 * v + 1.5 * a,
        6.0 * delta - 3.0 * v - 0.5 * a,
        0.0
    };
}

void FollowStrategy::sample_quintic(std::size_t i, double goal, double dt)
{
    auto & p = quintic_[i];
    const double duration = config_.trajectory_duration_s;
    p.elapsed_s = std::min(p.elapsed_s + dt, duration);
    const double u = p.elapsed_s / duration;
    const double position = u == 1.0 ? shadow_target_[i] :
        p.a0 + u * (p.a1 + u * (p.a2 + u * (p.a3 + u * (p.a4 + u * p.a5))));
    const double velocity = (p.a1 + u * (2.0 * p.a2 + u * (3.0 * p.a3 +
        u * (4.0 * p.a4 + u * 5.0 * p.a5)))) / duration;
    const double acceleration = (2.0 * p.a2 + u * (6.0 * p.a3 +
        u * (12.0 * p.a4 + u * 20.0 * p.a5))) / (duration * duration);

    // 即使目标反向或插值超调，位置步长和速度也分别受限。
    const double previous = position_[i];
    const double max_velocity = config_.max_velocity[i];
    const double max_step = max_velocity * dt;
    position_[i] = std::clamp(position,
        std::max(previous - max_step, std::min(previous, goal)),
        std::min(previous + max_step, std::max(previous, goal)));
    if (position_[i] != position || position_[i] == goal || u == 1.0) {
        velocity_[i] = position_[i] == goal ? 0.0 :
            std::clamp((position_[i] - previous) / dt, -max_velocity, max_velocity);
        acceleration_[i] = 0.0;
    } else {
        velocity_[i] = std::clamp(velocity, -max_velocity, max_velocity);
        acceleration_[i] = acceleration;
    }
}

}  // namespace engibot_arm_controller
