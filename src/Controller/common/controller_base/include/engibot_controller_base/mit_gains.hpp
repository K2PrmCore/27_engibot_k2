#ifndef ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_
#define ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_

#include <array>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_map.hpp>

namespace engibot_controller::mit
{

template <std::size_t JointCount>
struct JointGains
{
    std::array<double, JointCount> kp{};
    std::array<double, JointCount> kd{};
};

struct GainDefaults
{
    std::string section;
    std::vector<rclcpp::Parameter> parameters;

    const rclcpp::Parameter & find(const std::string & name) const
    {
        const std::string qualified_name = "/" + section + "/" + name;
        for (const auto & parameter : parameters) {
            if (parameter.get_name() == name || parameter.get_name() == qualified_name) {
                return parameter;
            }
        }
        throw std::runtime_error("公共 MIT 增益配置节 " + section + " 缺少参数 " + name);
    }

    double get_double(const std::string & name) const
    {
        const auto & parameter = find(name);
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
            throw std::runtime_error(
                "公共 MIT 增益参数 " + section + "/" + name + " 必须是浮点数");
        }
        return parameter.as_double();
    }

    std::vector<double> get_double_array(const std::string & name) const
    {
        const auto & parameter = find(name);
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
            throw std::runtime_error(
                "公共 MIT 增益参数 " + section + "/" + name + " 必须是浮点数组");
        }
        return parameter.as_double_array();
    }
};

inline GainDefaults load_gain_defaults(const std::string & section)
{
    std::string path = "engibot_controller_base/config/mit_gains.yaml";
    rclcpp::ParameterMap parameter_map;
    try {
        path = ament_index_cpp::get_package_share_directory("engibot_controller_base") +
            "/config/mit_gains.yaml";
        parameter_map = rclcpp::parameter_map_from_yaml_file(path);
    } catch (const std::exception & error) {
        throw std::runtime_error("无法读取公共 MIT 增益配置 " + path + "：" + error.what());
    }

    const std::string qualified_section = "/" + section;
    auto it = parameter_map.find(qualified_section);
    if (it == parameter_map.end()) {
        it = parameter_map.find(section);
    }
    if (it == parameter_map.end()) {
        throw std::runtime_error("公共 MIT 增益配置 " + path + " 缺少配置节 " + section);
    }
    return GainDefaults{section, it->second};
}

}  // namespace engibot_controller::mit

#endif  // ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_
