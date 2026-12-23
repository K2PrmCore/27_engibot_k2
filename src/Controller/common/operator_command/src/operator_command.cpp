#include "operator_command/operator_command.hpp"

namespace engibot_controller::operator_command {

bool parse_session_id(const std::string & frame_id, uint64_t & session)
{
    const std::string prefix(kSessionFramePrefix);
    if (frame_id.size() <= prefix.size() ||
        frame_id.compare(0, prefix.size(), prefix) != 0) {
        return false;
    }
    uint64_t value = 0;
    for (std::size_t index = prefix.size(); index < frame_id.size(); ++index) {
        const char character = frame_id[index];
        if (character < '0' || character > '9') {
            return false;
        }
        const uint64_t digit = static_cast<uint64_t>(character - '0');
        if (value > (std::numeric_limits<uint64_t>::max() - digit) / 10) {
            return false;
        }
        value = value * 10 + digit;
    }
    if (value == 0) {
        return false;
    }
    session = value;
    return true;
}

bool message_payload_valid(const Message & message)
{
    if (!valid_arm_mode(message.arm_mode)) {
        return false;
    }
    if (message.arm_manual_control && message.gantry_manual_control) {
        return false;
    }
    const double values[] = {
        message.chassis_twist.twist.linear.x, message.chassis_twist.twist.linear.y,
        message.chassis_twist.twist.linear.z, message.chassis_twist.twist.angular.x,
        message.chassis_twist.twist.angular.y, message.chassis_twist.twist.angular.z,
        message.arm_twist.twist.linear.x, message.arm_twist.twist.linear.y,
        message.arm_twist.twist.linear.z, message.arm_twist.twist.angular.x,
        message.arm_twist.twist.angular.y, message.arm_twist.twist.angular.z,
        message.gimbal_yaw_rate, message.gantry_vx_ratio, message.gantry_vy_ratio
    };
    for (const double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    if (message.gantry_vx_ratio < -1.0 || message.gantry_vx_ratio > 1.0 ||
        message.gantry_vy_ratio < -1.0 || message.gantry_vy_ratio > 1.0) {
        return false;
    }
    if (!message.gantry_manual_control &&
        (message.gantry_vx_ratio != 0.0 || message.gantry_vy_ratio != 0.0)) {
        return false;
    }
    if ((!message.arm_manual_control || message.arm_mode == kArmJointFollow) &&
        (message.arm_twist.twist.linear.x != 0.0 ||
         message.arm_twist.twist.linear.y != 0.0 ||
         message.arm_twist.twist.linear.z != 0.0 ||
         message.arm_twist.twist.angular.x != 0.0 ||
         message.arm_twist.twist.angular.y != 0.0 ||
         message.arm_twist.twist.angular.z != 0.0)) {
        return false;
    }
    return true;
}

bool message_values_valid(const Message & message)
{
    return message.sequence != 0 &&
        valid_epoch(message.swerve_epoch) &&
        valid_epoch(message.gimbal_epoch) &&
        valid_epoch(message.arm_epoch) &&
        valid_epoch(message.gantry_epoch) &&
        message_payload_valid(message);
}

AcceptResult ChannelStreamCache::accept(
    uint64_t session, uint64_t sequence,
    std::array<uint64_t, kChannelCount> epochs)
{
    if (session == 0 || sequence == 0) {
        return AcceptResult::Rejected;
    }
    bool new_session = false;
    if (!has_session_) {
        new_session = true;
    } else if (session < session_) {
        // 旧 Manager 会话的迟到帧不得回退状态。
        return AcceptResult::Rejected;
    } else if (session == session_) {
        if (sequence <= last_sequence_) {
            return AcceptResult::Rejected;
        }
    } else {
        new_session = true;
    }

    // 一旦会话与递增序号合法就消费该身份，即使下方通道代次非法也不回滚。
    has_session_ = true;
    session_ = session;
    last_sequence_ = sequence;
    if (new_session) {
        current_epochs_.fill(0);
    }

    bool epochs_valid = true;
    for (std::size_t index = 0; index < kChannelCount; ++index) {
        const uint64_t epoch = epochs[index];
        if (!valid_epoch(epoch)) {
            epochs_valid = false;
            break;
        }
        if (epoch == 0 || epoch == current_epochs_[index]) {
            continue;
        }
        if (epoch <= max_epochs_[index]) {
            // 已撤销的旧代次不能在收到 0 代次后重新授权。
            epochs_valid = false;
            break;
        }
    }
    if (!epochs_valid) {
        current_epochs_.fill(0);
        return AcceptResult::Revoked;
    }
    current_epochs_ = epochs;
    for (std::size_t index = 0; index < kChannelCount; ++index) {
        if (epochs[index] > max_epochs_[index]) {
            max_epochs_[index] = epochs[index];
        }
    }
    return AcceptResult::Accepted;
}

void ChannelStreamCache::clear()
{
    has_session_ = false;
    session_ = 0;
    last_sequence_ = 0;
    current_epochs_.fill(0);
    max_epochs_.fill(0);
}

AcceptResult CommandCache::accept(
    const Message & message, TimePoint received_at, CommandSnapshot & snapshot)
{
    uint64_t session = 0;
    if (message.sequence == 0 ||
        !parse_session_id(message.header.frame_id, session) ||
        !message_payload_valid(message)) {
        return AcceptResult::Rejected;
    }
    const std::array<uint64_t, kChannelCount> epochs{
        message.swerve_epoch, message.gimbal_epoch, message.arm_epoch,
        message.gantry_epoch};
    const AcceptResult result = stream_.accept(session, message.sequence, epochs);
    if (result != AcceptResult::Accepted) {
        if (result == AcceptResult::Revoked) {
            snapshot = CommandSnapshot{};
        }
        return result;
    }

    snapshot = CommandSnapshot{};
    snapshot.session = session;
    snapshot.sequence = message.sequence;
    snapshot.swerve_epoch = message.swerve_epoch;
    snapshot.gimbal_epoch = message.gimbal_epoch;
    snapshot.arm_epoch = message.arm_epoch;
    snapshot.gantry_epoch = message.gantry_epoch;
    snapshot.valid = true;
    snapshot.swerve_manual_control = message.swerve_manual_control;
    snapshot.gimbal_manual_control = message.gimbal_manual_control;
    snapshot.arm_manual_control = message.arm_manual_control;
    snapshot.gantry_manual_control = message.gantry_manual_control;
    snapshot.arm_mode = message.arm_mode;
    snapshot.chassis_vx = message.chassis_twist.twist.linear.x;
    snapshot.chassis_vy = message.chassis_twist.twist.linear.y;
    snapshot.chassis_wz = message.chassis_twist.twist.angular.z;
    snapshot.arm_vx = message.arm_twist.twist.linear.x;
    snapshot.arm_vy = message.arm_twist.twist.linear.y;
    snapshot.arm_vz = message.arm_twist.twist.linear.z;
    snapshot.arm_wx = message.arm_twist.twist.angular.x;
    snapshot.arm_wy = message.arm_twist.twist.angular.y;
    snapshot.arm_wz = message.arm_twist.twist.angular.z;
    snapshot.gimbal_yaw_rate = message.gimbal_yaw_rate;
    snapshot.gantry_vx_ratio = message.gantry_vx_ratio;
    snapshot.gantry_vy_ratio = message.gantry_vy_ratio;
    snapshot.received_at = received_at;
    return AcceptResult::Accepted;
}

void CommandCache::clear()
{
    stream_.clear();
}

SwerveMode resolve_swerve_mode(const CommandSnapshot & command)
{
    if (!command.valid || command.swerve_epoch == 0 ||
        !valid_epoch(command.swerve_epoch) || !command.swerve_manual_control) {
        return SwerveMode::Disabled;
    }
    return SwerveMode::Manual;
}

ArmMode resolve_arm_mode(const CommandSnapshot & command)
{
    if (!command.valid || command.arm_epoch == 0 ||
        !valid_epoch(command.arm_epoch)) {
        return ArmMode::Disabled;
    }
    if (!command.arm_manual_control || command.arm_mode == kArmLock) {
        return ArmMode::IdleLock;
    }
    switch (command.arm_mode) {
        case kArmGravity:
            return ArmMode::IdleGravity;
        case kArmJointFollow:
            return ArmMode::JointFollow;
        case kArmTeleop:
            return ArmMode::Teleop;
        default:
            return ArmMode::Unsupported;
    }
}

GimbalMode resolve_gimbal_mode(const CommandSnapshot & command)
{
    if (!command.valid || command.gimbal_epoch == 0 ||
        !valid_epoch(command.gimbal_epoch)) {
        return GimbalMode::Disabled;
    }
    return command.gimbal_manual_control && command.gimbal_yaw_rate != 0.0 ?
        GimbalMode::Velocity : GimbalMode::Hold;
}

GantryMode resolve_gantry_mode(const CommandSnapshot & command)
{
    if (!command.valid || command.gantry_epoch == 0 ||
        !valid_epoch(command.gantry_epoch)) {
        return GantryMode::Disabled;
    }
    if (!command.gantry_manual_control) {
        return GantryMode::Lock;
    }
    return GantryMode::Velocity;
}

}  // namespace engibot_controller::operator_command
