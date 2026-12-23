#include "arm_motion_controller/arm_motion_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace engibot_controller
{

void ArmMotionController::configure_leader_input()
{
    const auto node = get_node();
    const auto topic = node->get_parameter("leader_topic").as_string();
    leader_timeout_s_ = node->get_parameter("leader_timeout_s").as_double();
    joint_follow_duration_s_ = node->get_parameter("joint_follow_duration_s").as_double();
    auto limits = cartesian_motion_.joint_limits();
    limits.max_joint_velocity = node->get_parameter("joint_follow_max_velocity").as_double();
    if (topic.empty() || !std::isfinite(leader_timeout_s_) || leader_timeout_s_ <= 0.0 ||
        !std::isfinite(joint_follow_duration_s_) || joint_follow_duration_s_ <= 0.0 ||
        !joint_motion_.configure(limits)) {
        throw std::invalid_argument("操作臂话题、时限、轨迹时长或关节限值无效");
    }

    // 回调按关节名称重排，只把固定大小的数值快照交给实时线程。
    leader_buffer_ = std::make_shared<LeaderBuffer>();
    leader_subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [buffer = leader_buffer_, names = joint_names_, clock = node->get_clock(),
         timeout_s = leader_timeout_s_](const sensor_msgs::msg::JointState & msg) {
            const auto received_at = std::chrono::steady_clock::now();
            const auto now_ns = clock->now().nanoseconds();
            if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U) {
                buffer->latest.writeFromNonRT(LeaderSample{});
                return;
            }
            const auto stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
            if (stamp_ns <= 0 || stamp_ns > now_ns) {
                buffer->latest.writeFromNonRT(LeaderSample{});
                return;
            }
            if (stamp_ns <= buffer->last_stamp_ns) {
                return;
            }
            buffer->last_stamp_ns = stamp_ns;
            if ((now_ns - stamp_ns) * 1e-9 > timeout_s) {
                buffer->latest.writeFromNonRT(LeaderSample{});
                return;
            }
            LeaderSample sample;
            if (msg.name.size() != arm_reference::joint_count || msg.position.size() != arm_reference::joint_count ||
                msg.velocity.size() != arm_reference::joint_count) {
                buffer->latest.writeFromNonRT(sample);
                return;
            }
            for (std::size_t i = 0; i < arm_reference::joint_count; ++i) {
                const auto it = std::find(msg.name.begin(), msg.name.end(), names[i]);
                if (it == msg.name.end()) {
                    buffer->latest.writeFromNonRT(LeaderSample{});
                    return;
                }
                const auto index = static_cast<std::size_t>(it - msg.name.begin());
                if (!std::isfinite(msg.position[index]) || !std::isfinite(msg.velocity[index])) {
                    buffer->latest.writeFromNonRT(LeaderSample{});
                    return;
                }
                sample.target.position[i] = msg.position[index];
                sample.target.velocity[i] = msg.velocity[index];
            }
            sample.sampled_at = received_at - std::chrono::nanoseconds(now_ns - stamp_ns);
            sample.target.stamp_ns = stamp_ns;
            sample.target.valid = true;
            buffer->latest.writeFromNonRT(sample);
        });
}

void ArmMotionController::cleanup_controller()
{
    leader_subscription_.reset();
    leader_buffer_.reset();
}

bool ArmMotionController::update_joint_follow(
    const CommandContext & context, const Feedback & feedback, MotionOutput & output)
{
    const auto sample = *leader_buffer_->latest.readFromRT();
    // 回调可能在基类取时之后刚刚交付新帧。
    const auto now = std::chrono::steady_clock::now();
    if (!sample.target.valid || sample.sampled_at <= follow_after_ ||
        sample.sampled_at > now ||
        std::chrono::duration<double>(now - sample.sampled_at).count() >
            leader_timeout_s_ || context.dt > joint_follow_duration_s_) {
        return false;
    }

    // 下层首次进入跟踪和首次实际执行时均可能要求同步。
    const bool sync = exported_reference_sequence() == arm_reference::sync_reference_sequence;
    if (!following_ || sync) {
        joint_motion_.enter(feedback);
    }
    auto target = sample.target;
    target.duration_s = joint_follow_duration_s_;
    if (!joint_motion_.update(feedback, target, context.dt, output)) {
        // 被拒的目标不能因执行臂随后移动而重新生效。
        follow_after_ = now;
        return false;
    }
    return true;
}

}  // namespace engibot_controller
