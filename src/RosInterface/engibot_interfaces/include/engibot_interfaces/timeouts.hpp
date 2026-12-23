#ifndef ENGIBOT_INTERFACES__TIMEOUTS_HPP_
#define ENGIBOT_INTERFACES__TIMEOUTS_HPP_

#include <cstdint>
#include <stdexcept>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_map.hpp>

namespace engibot_interfaces
{
// 只在节点初始化或控制器声明参数时读取，ROS 参数仍可独立覆盖。
inline std::int64_t default_timeout_ms()
{
    static const auto timeout_ms = []() -> std::int64_t {
        const auto path = ament_index_cpp::get_package_share_directory(
            "engibot_interfaces") + "/config/timeouts.yaml";
        const auto parameters = rclcpp::parameter_map_from_yaml_file(path);
        for (const auto & section : parameters) {
            if (section.first != "/timeouts" && section.first != "timeouts") {
                continue;
            }
            for (const auto & parameter : section.second) {
                if ((parameter.get_name() == "timeout_ms" ||
                    parameter.get_name() == "/timeouts/timeout_ms") && parameter.as_int() > 0) {
                    return parameter.as_int();
                }
            }
        }
        throw std::runtime_error(path + " 中 timeout_ms 必须为正整数");
    }();
    return timeout_ms;
}

inline double default_timeout_s()
{
    return default_timeout_ms() * 0.001;
}
}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__TIMEOUTS_HPP_
