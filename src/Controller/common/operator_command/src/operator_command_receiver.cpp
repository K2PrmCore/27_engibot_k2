#include "operator_command/operator_command_receiver.hpp"

#include <stdexcept>
#include <utility>

namespace engibot_controller::operator_command {

void OperatorCommandReceiver::configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic)
{
    if (!node || topic.empty()) {
        throw std::invalid_argument("操作命令接收器需要有效节点和非空话题");
    }
    subscription_.reset();
    clear();
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    subscription_ = node->create_subscription<Message>(
        topic, qos,
        [this](const Message & message) {
            callback(message);
        });
}

void OperatorCommandReceiver::reset()
{
    subscription_.reset();
    clear();
}

void OperatorCommandReceiver::clear()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    cache_.clear();
    buffer_.writeFromNonRT(CommandSnapshot{});
}

const CommandSnapshot * OperatorCommandReceiver::read()
{
    return buffer_.readFromRT();
}

void OperatorCommandReceiver::callback(const Message & message)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    CommandSnapshot snapshot;
    switch (cache_.accept(message, std::chrono::steady_clock::now(), snapshot)) {
        case AcceptResult::Accepted:
            buffer_.writeFromNonRT(snapshot);
            break;
        case AcceptResult::Revoked:
            buffer_.writeFromNonRT(CommandSnapshot{});
            break;
        case AcceptResult::Rejected:
            break;
    }
}

}  // namespace engibot_controller::operator_command
