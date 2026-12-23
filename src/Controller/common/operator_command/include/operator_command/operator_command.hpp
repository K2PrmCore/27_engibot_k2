#ifndef OPERATOR_COMMAND__OPERATOR_COMMAND_HPP_
#define OPERATOR_COMMAND__OPERATOR_COMMAND_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include "input_interface/command_constants.hpp"
#include "input_interface/msg/operator_command.hpp"

namespace engibot_controller::operator_command {

using TimePoint = std::chrono::steady_clock::time_point;
using Message = input_interface::msg::OperatorCommand;

// Manager 发布小型单调计数器。链式接口值为 double，因此只接受并原样转发
// 不超过 2^53 - 1 的整数；共享 C++ 常量位于 command_constants.hpp，
// 旧名称在此保留。
using input_interface::command_constants::kMaxExactInteger;
using input_interface::command_constants::kArmLock;
using input_interface::command_constants::kArmGravity;
using input_interface::command_constants::kArmTeleop;
using input_interface::command_constants::kArmJointFollow;

static_assert(
    kArmLock == Message::ARM_LOCK,
    "command_constants kArmLock 必须与 OperatorCommand.msg ARM_LOCK 一致");
static_assert(
    kArmGravity == Message::ARM_GRAVITY,
    "command_constants kArmGravity 必须与 OperatorCommand.msg ARM_GRAVITY 一致");
static_assert(
    kArmTeleop == Message::ARM_TELEOP,
    "command_constants kArmTeleop 必须与 OperatorCommand.msg ARM_TELEOP 一致");
static_assert(kArmJointFollow == Message::ARM_JOINT_FOLLOW, "关节跟随模式码不一致");
inline constexpr const char * kSessionFramePrefix = "engibot_manager/";

// 保持旧线格式顺序：Swerve、Gimbal、Arm、Gantry（索引 0..3）。
enum class Channel { Swerve, Gimbal, Arm, Gantry };
enum class AcceptResult { Rejected, Accepted, Revoked };

inline constexpr std::size_t kChannelCount = 4;

inline constexpr std::size_t channel_index(Channel channel)
{
    switch (channel) {
        case Channel::Swerve:
            return 0;
        case Channel::Gimbal:
            return 1;
        case Channel::Arm:
            return 2;
        case Channel::Gantry:
            return 3;
    }
    return 0;
}

struct CommandSnapshot {
    uint64_t session{0};
    uint64_t sequence{0};
    uint64_t swerve_epoch{0};
    uint64_t gimbal_epoch{0};
    uint64_t arm_epoch{0};
    uint64_t gantry_epoch{0};
    bool valid{false};
    bool swerve_manual_control{false};
    bool gimbal_manual_control{false};
    bool arm_manual_control{false};
    bool gantry_manual_control{false};
    uint8_t arm_mode{kArmLock};
    double chassis_vx{0.0};
    double chassis_vy{0.0};
    double chassis_wz{0.0};
    double arm_vx{0.0};
    double arm_vy{0.0};
    double arm_vz{0.0};
    double arm_wx{0.0};
    double arm_wy{0.0};
    double arm_wz{0.0};
    double gimbal_yaw_rate{0.0};
    double gantry_vx_ratio{0.0};
    double gantry_vy_ratio{0.0};
    TimePoint received_at{};
};

template<typename Snapshot>
inline uint64_t channel_epoch(const Snapshot & snapshot, Channel channel)
{
    switch (channel) {
        case Channel::Swerve:
            return snapshot.swerve_epoch;
        case Channel::Gimbal:
            return snapshot.gimbal_epoch;
        case Channel::Arm:
            return snapshot.arm_epoch;
        case Channel::Gantry:
            return snapshot.gantry_epoch;
    }
    return 0;
}

inline bool valid_arm_mode(uint8_t mode)
{
    return mode == kArmLock || mode == kArmGravity ||
        mode == kArmTeleop || mode == kArmJointFollow;
}

inline bool valid_epoch(uint64_t epoch)
{
    return epoch <= kMaxExactInteger;
}

// 解析 header.frame_id 中的 "engibot_manager/<session>"。正式链要求会话为正整数，
// 格式错误、空串与零会话均拒绝。
bool parse_session_id(const std::string & frame_id, uint64_t & session);

bool message_payload_valid(const Message & message);

bool message_values_valid(const Message & message);

// 单路接收流共享的按值身份与通道代次状态。CommandCache 与 EnableCache 各自
// 持有独立实例，因此两路流分别维护会话/序号基线与代次历史。被拒绝的身份帧
// 不推进也不刷新；身份合法的新会话/序号若携带非法或已撤销通道代次则返回
// Revoked。调用方负责把接受或撤销结果转换到自身快照。
class ChannelStreamCache {
public:
    AcceptResult accept(
        uint64_t session, uint64_t sequence,
        std::array<uint64_t, kChannelCount> epochs);
    void clear();

private:
    bool has_session_{false};
    uint64_t session_{0};
    uint64_t last_sequence_{0};
    std::array<uint64_t, kChannelCount> current_epochs_{};
    std::array<uint64_t, kChannelCount> max_epochs_{};
};

// 仅上层控制器使用的非实时 OperatorCommand 接收状态。格式错误、重复、
// 乱序或旧会话帧直接拒绝且不刷新新鲜度；一旦接受新会话/序号身份，若帧中
// 出现越界或已撤销的旧通道代次则立即撤销缓存快照（AcceptResult::Revoked），
// 否则写入接受后的定长快照。
class CommandCache {
public:
    AcceptResult accept(
        const Message & message, TimePoint received_at, CommandSnapshot & snapshot);
    void clear();

private:
    ChannelStreamCache stream_;
};

template<typename Snapshot>
inline bool is_fresh(const Snapshot & command, TimePoint now, double timeout_s)
{
    return command.valid &&
        valid_epoch(command.swerve_epoch) &&
        valid_epoch(command.gimbal_epoch) &&
        valid_epoch(command.arm_epoch) &&
        valid_epoch(command.gantry_epoch) &&
        std::isfinite(timeout_s) && timeout_s > 0.0 &&
        command.received_at != TimePoint{} && command.received_at <= now &&
        std::chrono::duration<double>(now - command.received_at).count() <= timeout_s;
}

enum class SwerveMode { Disabled, Manual };

SwerveMode resolve_swerve_mode(const CommandSnapshot & command);

enum class ArmMode { Disabled, IdleLock, IdleGravity, Teleop, JointFollow, Unsupported };

ArmMode resolve_arm_mode(const CommandSnapshot & command);

enum class GimbalMode { Disabled, Hold, Velocity };

GimbalMode resolve_gimbal_mode(const CommandSnapshot & command);

enum class GantryMode { Disabled, Velocity, Lock };

GantryMode resolve_gantry_mode(const CommandSnapshot & command);

inline bool to_exact_double(uint64_t value, double & out)
{
    if (value > kMaxExactInteger) {
        return false;
    }
    out = static_cast<double>(value);
    return true;
}

inline bool is_exact_nonnegative_integer(double value, uint64_t & out)
{
    if (!std::isfinite(value) || value < 0.0 ||
        value > static_cast<double>(kMaxExactInteger) ||
        std::trunc(value) != value) {
        return false;
    }
    out = static_cast<uint64_t>(value);
    return true;
}

}  // namespace engibot_controller::operator_command

#endif  // OPERATOR_COMMAND__OPERATOR_COMMAND_HPP_
