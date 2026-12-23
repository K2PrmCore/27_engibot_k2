#ifndef OPERATOR_COMMAND__ENABLE_RECEIVER_HPP_
#define OPERATOR_COMMAND__ENABLE_RECEIVER_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "input_interface/msg/enable_command.hpp"
#include "operator_command/operator_command.hpp"

namespace engibot_controller::operator_command {

using EnableMessage = input_interface::msg::EnableCommand;

struct EnableSnapshot {
    uint64_t session{0};
    uint64_t sequence{0};
    uint64_t swerve_epoch{0};
    uint64_t gimbal_epoch{0};
    uint64_t arm_epoch{0};
    uint64_t gantry_epoch{0};
    bool valid{false};
    TimePoint received_at{};
};

// 单个 MIT 下层控制器使用的非实时 /robot/enable 接收状态。它持有按值的
// 流身份与通道代次状态，独立于命令流。重复、乱序、旧会话或格式错误的身份帧
// 直接拒绝且不刷新新鲜度；身份合法但通道代次越界或已撤销时立即撤销授权快照
// （AcceptResult::Revoked）。相同合法代次的重复心跳刷新新鲜度。
class EnableCache {
public:
    AcceptResult accept(
        const EnableMessage & message, TimePoint received_at, EnableSnapshot & snapshot);
    void clear();

private:
    ChannelStreamCache stream_;
};

// 在单个 MIT 下层控制器中订阅 reliable/volatile 深度 1 的 /robot/enable 话题。
// 回调先校验并去重授权帧再写入定长快照；read_epoch() 在实时更新路径上非阻塞
// 且无动态分配。授权缺失、过期、撤销或代次不匹配时返回 0，使运动参考本身
// 无法单独使能电机。
class EnableReceiver {
public:
    EnableReceiver() = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
        const std::string & topic, Channel channel);
    void reset();
    void clear();
    std::uint64_t read_epoch(std::chrono::steady_clock::time_point now, double timeout_s);

private:
    void callback(const EnableMessage & message);

    std::mutex state_mutex_;
    EnableCache cache_;
    Channel channel_{Channel::Arm};
    realtime_tools::RealtimeBuffer<EnableSnapshot> buffer_;
    rclcpp::Subscription<EnableMessage>::SharedPtr subscription_;
};

}  // namespace engibot_controller::operator_command

#endif  // OPERATOR_COMMAND__ENABLE_RECEIVER_HPP_
