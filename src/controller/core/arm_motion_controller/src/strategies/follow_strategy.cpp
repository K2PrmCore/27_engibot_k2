#include "arm_motion_controller/strategies/follow_strategy.hpp"

namespace engibot_arm_controller{

void FollowStrategy::onEnter(
    const MotionState & state,
    const rclcpp::Time & now){

        ArmCurrentState initial_state;

        initial_state.q.assign(
            state.position.begin(), state.position.end());

        initial_state.dq.assign(
            state.velocity.begin(), state.velocity.end());

        initial_state.ddq.assign(MotionDof, 0.0);

        reset(initial_state, now);

}

bool FollowStrategy::update(
    const MotionState & state,
    const MotionTarget & target,
    const rclcpp::Time & now,
    double dt,
    MotionOutput& output){

    output = MotionOutput{};

    if (!configured_ || !target.valid ||
        !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }

    if (!std::all_of(
            target.position.begin(), target.position.end(),
            [](double value) { return std::isfinite(value); })) {
        return false;
    }

    if (target.position.size() != config_.dof) {
        return false;
    }

    for (size_t i = 0; i < config_.dof; ++i) {
        const double real_goal = target.position[i];
        const double sync_error = wrapDelta(real_goal - q_cmd_[i]);

        if (is_tracking_[i]) {
            if (std::abs(sync_error) > config_.desync_threshold) {
                is_tracking_[i] = false;
                shadow_target_pos_[i] = q_cmd_[i];
                start_times_[i] = now;
                updateQuinticParams(i, shadow_target_pos_[i], config_.trajectory_duration);
            } else {
                q_cmd_[i] = real_goal;
                dq_cmd_[i] = 0.0;
                ddq_cmd_[i] = 0.0;
            }
        }

        if (!is_tracking_[i]) {
            // 1. 先推进上一周期已经在运行的轨迹。
            sampleActiveQuintic(i, now);

            // 2. 已足够接近小臂目标：从下周期开始直接跟随。
            const double new_error = wrapDelta(real_goal - q_cmd_[i]);
            if (std::abs(new_error) < config_.sync_threshold) {
                is_tracking_[i] = true;
                continue;
            }

            // 3. 未同步：影子目标只允许按有限速度向小臂目标靠近。
            double diff = wrapDelta(real_goal - shadow_target_pos_[i]);
            const double max_step = config_.max_joint_velocity * dt;

            if (std::abs(diff) > max_step) {
                diff = std::copysign(max_step, diff);
            }

            if (std::abs(diff) > 1e-6) {
                shadow_target_pos_[i] += diff;

                // 4. 用刚采样到的 q/dq/ddq 作为下一段轨迹初值。
                updateQuinticParams(
                    i,
                    shadow_target_pos_[i],
                    config_.trajectory_duration);
                start_times_[i] = now;
            }
        }
    }

    if (q_cmd_.size() != MotionDof ||
        dq_cmd_.size() != MotionDof) {
        return false;
    }

    std::copy(q_cmd_.begin(), q_cmd_.end(), output.position.begin());
    std::copy(dq_cmd_.begin(), dq_cmd_.end(), output.velocity.begin());

    output.valid = true;
    output.status = MotionStatus::Running;

    return true;

}

bool FollowStrategy::configure(const ArmFollowConfig & config){
    if (config.dof != MotionDof) {
        return false;
    }

    if (config.trajectory_duration <= 0.0) {
        return false;
    }

    if (config.max_joint_velocity <= 0.0) {
        return false;
    }

    if (config.sync_threshold < 0.0 ||
        config.desync_threshold < 0.0 ||
        config.sync_threshold > config.desync_threshold) {
    return false;
    }

    config_ = config;

    q_cmd_.assign(config_.dof, 0.0);
    dq_cmd_.assign(config_.dof, 0.0);
    ddq_cmd_.assign(config_.dof, 0.0);
    shadow_target_pos_.assign(config_.dof, 0.0);
    params_.assign(config_.dof, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    start_times_.assign(config_.dof, rclcpp::Time(0, 0, RCL_ROS_TIME));
    is_tracking_.assign(config_.dof, false);

    configured_ = true;
    return true;
}

void FollowStrategy::sampleActiveQuintic(
    size_t i,
    const rclcpp::Time & now)
{
    double t = (now - start_times_[i]).seconds();
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > config_.trajectory_duration) {
        t = config_.trajectory_duration;
    }

    const auto & p = params_[i];
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;

    q_cmd_[i] =
        p.a0 + p.a1 * t + p.a2 * t2 + p.a3 * t3 +
        p.a4 * t4 + p.a5 * t5;

    dq_cmd_[i] =
        p.a1 + 2.0 * p.a2 * t + 3.0 * p.a3 * t2 +
        4.0 * p.a4 * t3 + 5.0 * p.a5 * t4;

    ddq_cmd_[i] =
        2.0 * p.a2 + 6.0 * p.a3 * t +
        12.0 * p.a4 * t2 + 20.0 * p.a5 * t3;
}

void FollowStrategy::updateQuinticParams(size_t i, double goal, double duration){
    if (i >= config_.dof) {
        return;
    }

    double T = duration;
    if (T < 0.01) {
        T = 0.01;
    }

    const double q0 = q_cmd_[i];
    const double v0 = dq_cmd_[i];
    const double a0 = ddq_cmd_[i];
    const double qf = goal;

    auto & p = params_[i];
    p.a0 = q0;
    p.a1 = v0;
    p.a2 = 0.5 * a0;

    const double T2 = T * T;
    const double T3 = T2 * T;
    const double T4 = T3 * T;
    const double T5 = T4 * T;

    p.a3 =
        (20.0 * qf - 20.0 * q0 - 12.0 * v0 * T - 3.0 * a0 * T2) /
        (2.0 * T3);

    p.a4 =
        (30.0 * q0 - 30.0 * qf + 16.0 * v0 * T + 3.0 * a0 * T2) /
        (2.0 * T4);

    p.a5 =
        (12.0 * qf - 12.0 * q0 - 6.0 * v0 * T - a0 * T2) /
        (2.0 * T5);
}


double FollowStrategy::wrapDelta(double delta){
    return std::remainder(delta, 2.0 * M_PI);
}

void FollowStrategy::reset(
    const ArmCurrentState & current_state,
    const rclcpp::Time & now){

    if (!configured_ ||
        current_state.q.size() != config_.dof ||
        current_state.dq.size() != config_.dof ||
        current_state.ddq.size() != config_.dof) 
        return;
        

    for (size_t i = 0; i < config_.dof; ++i) {
        q_cmd_[i] = current_state.q[i];
        dq_cmd_[i] = current_state.dq[i];
        ddq_cmd_[i] = current_state.ddq[i];
        shadow_target_pos_[i] = current_state.q[i];
        start_times_[i] = now;
        is_tracking_[i] = false;
        updateQuinticParams(i, shadow_target_pos_[i], config_.trajectory_duration);
    }
}





}


