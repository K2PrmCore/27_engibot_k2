#ifndef GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_
#define GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "gimbal_mit_controller/gimbal_reference.hpp"

namespace engibot_controller
{

// 云台 5 槽布局与释放协议：会话/代次首拍和失效走连续零帧，有效零速保留时间戳与代次。
struct GimbalMotionSpec
{
    // 读到的目标只保留角速度与原命令接收时间；代次由基类统一注入。
    struct Target
    {
        double yaw_rate{0.0};
        gimbal_reference::TimePoint received_at{};
    };

    struct Reference
    {
        double yaw_rate{0.0};
        gimbal_reference::TimePoint received_at{};
    };

    using Frame = std::array<double, gimbal_reference::count>;

    static constexpr std::size_t reference_count = gimbal_reference::count;
    static constexpr std::size_t sequence_slot = gimbal_reference::reference_sequence;
    static constexpr std::size_t epoch_slot = gimbal_reference::enable_epoch;
    static constexpr operator_command::Channel channel =
        operator_command::Channel::Gimbal;
    static constexpr ReferenceReleasePolicy release_policy =
        ReferenceReleasePolicy::ZeroFrameContinuous;

    static std::vector<std::string> reference_names(const std::string & joint_name)
    {
        return gimbal_reference::names(joint_name);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        using namespace std::chrono;
        namespace ref = gimbal_reference;
        const auto elapsed = reference.received_at.time_since_epoch();
        const auto sec = duration_cast<seconds>(elapsed);
        const auto nsec = duration_cast<nanoseconds>(elapsed - sec);
        frame[ref::velocity] = reference.yaw_rate;
        frame[ref::command_received_sec] = static_cast<double>(sec.count());
        frame[ref::command_received_nsec] = static_cast<double>(nsec.count());
    }
};

}  // namespace engibot_controller

#endif  // GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_SPEC_HPP_
