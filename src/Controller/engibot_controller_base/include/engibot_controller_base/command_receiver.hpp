#ifndef ENGIBOT_CONTROLLER_BASE__COMMAND_RECEIVER_HPP_
#define ENGIBOT_CONTROLLER_BASE__COMMAND_RECEIVER_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "engibot_interfaces/command_constants.hpp"
#include "engibot_interfaces/msg/control_command.hpp"

namespace engibot_controller
{

namespace command_constants = engibot_interfaces::command_constants;

using TimePoint = std::chrono::steady_clock::time_point;
using ControlCommandMessage = engibot_interfaces::msg::ControlCommand;

// 实时快照为定长 POD，不含动态分配。
struct ControlCommandSnapshot
{
    bool valid{false};
    uint64_t manager_session{0};
    uint64_t sequence{0};
    uint64_t authorization_generation{0};
    std::array<char, 32> source{};
    uint8_t swerve_mode{0};
    uint8_t gimbal_mode{0};
    uint8_t arm_mode{0};
    uint8_t gantry_mode{0};
    uint8_t shooter_mode{0};
    uint8_t shooter_fire_mode{0};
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
    double gantry_vx{0.0};
    double gantry_vy{0.0};
    double shooter_pitch_rate{0.0};
    double shooter_yaw_rate{0.0};
    TimePoint received_at{};
};

// 单路控制命令接收状态：同一 Manager session 内 sequence 严格递增，
// authorization_generation 不回退；新 session 重置基线与最大代次。
class ControlCommandCache
{
public:
    bool accept(
        const ControlCommandMessage & message, TimePoint received_at,
        ControlCommandSnapshot & snapshot)
    {
        if (message.manager_session == 0 || message.sequence == 0) {
            return false;
        }
        bool new_session = false;
        if (!has_session_) {
            new_session = true;
        } else if (message.manager_session < session_) {
            return false;
        } else if (message.manager_session == session_) {
            if (message.sequence <= last_sequence_ ||
                message.authorization_generation < max_generation_) {
                return false;
            }
        } else {
            new_session = true;
        }
        if (new_session) {
            has_session_ = true;
            session_ = message.manager_session;
            last_sequence_ = 0;
            max_generation_ = 0;
        }
        last_sequence_ = message.sequence;
        if (message.authorization_generation > max_generation_) {
            max_generation_ = message.authorization_generation;
        }

        snapshot = ControlCommandSnapshot{};
        snapshot.valid = true;
        snapshot.manager_session = message.manager_session;
        snapshot.sequence = message.sequence;
        snapshot.authorization_generation = message.authorization_generation;
        const std::size_t source_size = std::min(
            message.source.size(), snapshot.source.size() - 1);
        if (source_size > 0) {
            std::memcpy(snapshot.source.data(), message.source.data(), source_size);
        }
        snapshot.source[source_size] = '\0';
        snapshot.swerve_mode = message.swerve_mode;
        snapshot.gimbal_mode = message.gimbal_mode;
        snapshot.arm_mode = message.arm_mode;
        snapshot.gantry_mode = message.gantry_mode;
        snapshot.shooter_mode = message.shooter_mode;
        snapshot.shooter_fire_mode = message.shooter_fire_mode;
        snapshot.chassis_vx = message.chassis_twist.linear.x;
        snapshot.chassis_vy = message.chassis_twist.linear.y;
        snapshot.chassis_wz = message.chassis_twist.angular.z;
        snapshot.arm_vx = message.arm_twist.linear.x;
        snapshot.arm_vy = message.arm_twist.linear.y;
        snapshot.arm_vz = message.arm_twist.linear.z;
        snapshot.arm_wx = message.arm_twist.angular.x;
        snapshot.arm_wy = message.arm_twist.angular.y;
        snapshot.arm_wz = message.arm_twist.angular.z;
        snapshot.gimbal_yaw_rate = message.gimbal_yaw_rate;
        snapshot.gantry_vx = message.gantry_vx;
        snapshot.gantry_vy = message.gantry_vy;
        snapshot.shooter_pitch_rate = message.shooter_pitch_rate;
        snapshot.shooter_yaw_rate = message.shooter_yaw_rate;
        snapshot.received_at = received_at;
        return true;
    }

    void clear()
    {
        has_session_ = false;
        session_ = 0;
        last_sequence_ = 0;
        max_generation_ = 0;
    }

private:
    bool has_session_{false};
    uint64_t session_{0};
    uint64_t last_sequence_{0};
    uint64_t max_generation_{0};
};

class ControlCommandReceiver
{
public:
    void configure(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic)
    {
        subscription_.reset();
        clear();
        const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
        subscription_ = node->create_subscription<ControlCommandMessage>(
            topic, qos,
            [this](const ControlCommandMessage & message) {
                callback(message);
            });
    }

    void reset()
    {
        subscription_.reset();
        clear();
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cache_.clear();
        buffer_.writeFromNonRT(ControlCommandSnapshot{});
    }

    const ControlCommandSnapshot * read()
    {
        return buffer_.readFromRT();
    }

private:
    void callback(const ControlCommandMessage & message)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        ControlCommandSnapshot snapshot;
        if (cache_.accept(message, std::chrono::steady_clock::now(), snapshot)) {
            buffer_.writeFromNonRT(snapshot);
        }
    }

    std::mutex state_mutex_;
    ControlCommandCache cache_;
    realtime_tools::RealtimeBuffer<ControlCommandSnapshot> buffer_;
    rclcpp::Subscription<ControlCommandMessage>::SharedPtr subscription_;
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__COMMAND_RECEIVER_HPP_
