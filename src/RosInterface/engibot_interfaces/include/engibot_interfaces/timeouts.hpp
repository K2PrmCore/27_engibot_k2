#ifndef ENGIBOT_INTERFACES__TIMEOUTS_HPP_
#define ENGIBOT_INTERFACES__TIMEOUTS_HPP_

#include <cstdint>

namespace engibot_interfaces
{

// 输入链路、授权、电机反馈、使能确认及传感器的公共默认超时基准；
// 各节点与控制器仍可通过各自的 ROS 参数独立覆盖。
inline constexpr std::int64_t kDefaultTimeoutMs = 200;
inline constexpr double kDefaultTimeoutS = 0.2;

inline constexpr std::int64_t default_timeout_ms() noexcept
{
    return kDefaultTimeoutMs;
}

inline constexpr double default_timeout_s() noexcept
{
    return kDefaultTimeoutS;
}

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__TIMEOUTS_HPP_
