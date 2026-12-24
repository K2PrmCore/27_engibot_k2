#ifndef ARM_CONTROLLER__INTERNAL__LEADER_RECEIVER_HPP_
#define ARM_CONTROLLER__INTERNAL__LEADER_RECEIVER_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "arm_controller/internal/arm_types.hpp"
#include "engibot_controller_base/command_receiver.hpp"

namespace engibot_controller
{

// 操作臂 JointState 订阅与实时缓存：按关节名唯一提取六轴状态（兼容包含额外夹爪关节的消息）。
class LeaderReceiver
{
public:
    void configure(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
        const std::string & topic,
        const std::array<std::string, arm_joint_count> & joint_names,
        double timeout_s)
    {
        reset();
        buffer_ = std::make_shared<Buffer>();
        subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
            topic, rclcpp::SensorDataQoS().keep_last(1),
            [buffer = buffer_, names = joint_names, clock = node->get_clock(), timeout_s](
                const sensor_msgs::msg::JointState & msg) {
                const auto received_at = std::chrono::steady_clock::now();
                const auto now_ns = clock->now().nanoseconds();
                if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U) {
                    buffer->latest.writeFromNonRT(Sample{});
                    return;
                }
                const auto stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
                if (stamp_ns <= 0 || stamp_ns > now_ns) {
                    buffer->latest.writeFromNonRT(Sample{});
                    return;
                }
                if (stamp_ns <= buffer->last_stamp_ns) {
                    return;
                }
                buffer->last_stamp_ns = stamp_ns;
                if ((now_ns - stamp_ns) * 1e-9 > timeout_s) {
                    buffer->latest.writeFromNonRT(Sample{});
                    return;
                }
                if (msg.name.size() < arm_joint_count ||
                    msg.position.size() != msg.name.size() ||
                    msg.velocity.size() != msg.name.size()) {
                    buffer->latest.writeFromNonRT(Sample{});
                    return;
                }
                Sample sample;
                for (std::size_t i = 0; i < arm_joint_count; ++i) {
                    const auto it = std::find(msg.name.begin(), msg.name.end(), names[i]);
                    if (it == msg.name.end() ||
                        std::find(it + 1, msg.name.end(), names[i]) != msg.name.end()) {
                        buffer->latest.writeFromNonRT(Sample{});
                        return;
                    }
                    const auto index = static_cast<std::size_t>(it - msg.name.begin());
                    if (!std::isfinite(msg.position[index]) ||
                        !std::isfinite(msg.velocity[index])) {
                        buffer->latest.writeFromNonRT(Sample{});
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

    void reset()
    {
        subscription_.reset();
        buffer_.reset();
    }

    bool read_fresh(
        TimePoint now, TimePoint follow_after, double timeout_s,
        JointTrajectoryTarget & target) const
    {
        target = JointTrajectoryTarget{};
        if (!buffer_) {
            return false;
        }
        const auto sample = *buffer_->latest.readFromRT();
        if (!sample.target.valid || sample.sampled_at <= follow_after ||
            sample.sampled_at > now ||
            std::chrono::duration<double>(now - sample.sampled_at).count() > timeout_s) {
            return false;
        }
        target = sample.target;
        return true;
    }

private:
    struct Sample
    {
        JointTrajectoryTarget target{};
        TimePoint sampled_at{};
    };

    struct Buffer
    {
        realtime_tools::RealtimeBuffer<Sample> latest;
        std::int64_t last_stamp_ns{0};
    };

    std::shared_ptr<Buffer> buffer_;
    // subscription_ 放在最后，确保析构时先停止回调再释放 buffer_。
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

}  // namespace engibot_controller

#endif  // ARM_CONTROLLER__INTERNAL__LEADER_RECEIVER_HPP_
