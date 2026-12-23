#ifndef OPERATOR_COMMAND__OPERATOR_COMMAND_RECEIVER_HPP_
#define OPERATOR_COMMAND__OPERATOR_COMMAND_RECEIVER_HPP_

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "operator_command/operator_command.hpp"

namespace engibot_controller::operator_command {

// 上层控制器对单一 reliable/volatile 深度 1 的 /robot/command 话题订阅。
// 回调先校验并去重消息再写入定长快照，撤销代次时立即清空快照；read() 在实时
// 更新路径上非阻塞且无动态分配。下层控制器使用 EnableReceiver。
class OperatorCommandReceiver {
public:
    OperatorCommandReceiver() = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic);
    void reset();
    void clear();
    const CommandSnapshot * read();

private:
    void callback(const Message & message);

    std::mutex state_mutex_;
    CommandCache cache_;
    realtime_tools::RealtimeBuffer<CommandSnapshot> buffer_;
    rclcpp::Subscription<Message>::SharedPtr subscription_;
};

}  // namespace engibot_controller::operator_command

#endif  // OPERATOR_COMMAND__OPERATOR_COMMAND_RECEIVER_HPP_
