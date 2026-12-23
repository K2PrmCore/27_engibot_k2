#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace engibot_mujoco
{

inline std::vector<double> parse_numbers(
    const char * text, std::size_t count, const std::string & context)
{
    if (!text) {
        throw std::runtime_error(context + "：缺少值");
    }
    std::istringstream stream(text);
    std::vector<double> values;
    double value = 0.0;
    while (stream >> value) {
        values.push_back(value);
    }
    if (!stream.eof() || values.size() != count) {
        throw std::runtime_error(context + "：期望 " + std::to_string(count) +
            " 个数，实际为 '" + text + "'");
    }
    for (const double item : values) {
        if (!std::isfinite(item)) {
            throw std::runtime_error(context + "：非有限数值");
        }
    }
    return values;
}

inline std::array<double, 4> normalize_quat(
    std::array<double, 4> quat, const std::string & context)
{
    const double norm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] +
        quat[2] * quat[2] + quat[3] * quat[3]);
    if (!(norm > 1e-9) || !std::isfinite(norm)) {
        throw std::runtime_error(context + "：四元数为零或无效");
    }
    for (double & item : quat) {
        item /= norm;
    }
    return quat;
}

}  // namespace engibot_mujoco
