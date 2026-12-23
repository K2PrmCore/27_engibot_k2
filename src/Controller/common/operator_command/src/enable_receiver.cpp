#include "operator_command/enable_receiver.hpp"

#include <stdexcept>
#include <utility>

namespace engibot_controller::operator_command {

AcceptResult EnableCache::accept(
    const EnableMessage & message, TimePoint received_at, EnableSnapshot & snapshot)
{
    const std::array<uint64_t, kChannelCount> epochs{
        message.swerve_epoch, message.gimbal_epoch, message.arm_epoch,
        message.gantry_epoch};
    const AcceptResult result =
        stream_.accept(message.session, message.sequence, epochs);
    if (result != AcceptResult::Accepted) {
        if (result == AcceptResult::Revoked) {
            snapshot = EnableSnapshot{};
        }
        return result;
    }

    snapshot = EnableSnapshot{};
    snapshot.session = message.session;
    snapshot.sequence = message.sequence;
    snapshot.swerve_epoch = message.swerve_epoch;
    snapshot.gimbal_epoch = message.gimbal_epoch;
    snapshot.arm_epoch = message.arm_epoch;
    snapshot.gantry_epoch = message.gantry_epoch;
    snapshot.valid = true;
    snapshot.received_at = received_at;
    return AcceptResult::Accepted;
}

void EnableCache::clear()
{
    stream_.clear();
}

void EnableReceiver::configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & topic, Channel channel)
{
    if (!node || topic.empty()) {
        throw std::invalid_argument("使能接收器需要有效节点和非空话题");
    }
    switch (channel) {
        case Channel::Swerve:
        case Channel::Gimbal:
        case Channel::Arm:
        case Channel::Gantry:
            break;
        default:
            throw std::invalid_argument("使能接收器需要有效通道");
    }
    subscription_.reset();
    clear();
    channel_ = channel;
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    subscription_ = node->create_subscription<EnableMessage>(
        topic, qos,
        [this](const EnableMessage & message) {
            callback(message);
        });
}

void EnableReceiver::reset()
{
    subscription_.reset();
    clear();
}

void EnableReceiver::clear()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    cache_.clear();
    buffer_.writeFromNonRT(EnableSnapshot{});
}

std::uint64_t EnableReceiver::read_epoch(
    std::chrono::steady_clock::time_point now, double timeout_s)
{
    const EnableSnapshot * snapshot = buffer_.readFromRT();
    if (!snapshot || !is_fresh(*snapshot, now, timeout_s)) {
        return 0;
    }
    const uint64_t epoch = channel_epoch(*snapshot, channel_);
    if (epoch == 0 || !valid_epoch(epoch)) {
        return 0;
    }
    return epoch;
}

void EnableReceiver::callback(const EnableMessage & message)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    EnableSnapshot snapshot;
    switch (cache_.accept(message, std::chrono::steady_clock::now(), snapshot)) {
        case AcceptResult::Accepted:
            buffer_.writeFromNonRT(snapshot);
            break;
        case AcceptResult::Revoked:
            buffer_.writeFromNonRT(EnableSnapshot{});
            break;
        case AcceptResult::Rejected:
            break;
    }
}

}  // namespace engibot_controller::operator_command
