#ifndef GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_
#define GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_

#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller::gimbal_reference
{

inline constexpr std::size_t joint_count = 1;

// 稳态时钟时间戳属于原始操作命令而非控制拍，拆成整秒与纳秒余数传递，
// 使故障时间门槛在系统运行 2^53 ns 后仍保持精确。
enum Slot : std::size_t
{
    velocity,
    command_received_sec,
    command_received_nsec,
    reference_sequence,
    enable_epoch,
    count
};

inline std::vector<std::string> names(const std::string & joint)
{
    return {joint + "/velocity", "command_received_sec", "command_received_nsec",
        mit::reference_sequence_interface_name, mit::enable_epoch_interface_name};
}

using TimePoint = std::chrono::steady_clock::time_point;

inline bool decode_stamp(double sec, double nsec, TimePoint now, TimePoint & received_at)
{
    using namespace std::chrono;
    const auto elapsed = now.time_since_epoch();
    const auto whole = duration_cast<seconds>(elapsed);
    if (!(sec >= 0.0 && sec <= whole.count() && sec == std::trunc(sec)) ||
        !(nsec >= 0.0 && nsec < 1.0e9 && nsec == std::trunc(nsec)) ||
        (sec == whole.count() && nsec > duration_cast<nanoseconds>(elapsed - whole).count())) {
        return false;
    }
    received_at = TimePoint{seconds{static_cast<seconds::rep>(sec)} +
        nanoseconds{static_cast<nanoseconds::rep>(nsec)}};
    return true;
}

}  // namespace engibot_controller::gimbal_reference

#endif  // GIMBAL_MIT_CONTROLLER__GIMBAL_REFERENCE_HPP_
