#ifndef ENGIBOT_CONTROLLER_BASE__UPPER_JOINT_STATES_HPP_
#define ENGIBOT_CONTROLLER_BASE__UPPER_JOINT_STATES_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <hardware_interface/loaned_state_interface.hpp>

#include "engibot_controller_base/lower_controller_base.hpp"
#include "engibot_controller_base/mit_joint_interfaces.hpp"

namespace engibot_controller
{

// 上层关节四状态接口（position、velocity、feedback_age、error_label）的公共绑定与读取。
// 只保存绑定后的接口索引，不长期保存裸引用或悬空指针；内部为定长数组，无动态分配。
template<std::size_t JointCount>
class UpperJointStates
{
public:
    using JointNames = std::array<std::string, JointCount>;

    static constexpr std::size_t field_count = mit::upper_state_interface_names.size();
    static constexpr std::size_t state_count = JointCount * field_count;

    // 按关节顺序列出四个标准状态接口名，例如 joint/position、joint/velocity。
    static std::vector<std::string> state_names(const JointNames & joints)
    {
        std::vector<std::string> names;
        names.reserve(JointCount * mit::upper_state_interface_names.size());
        append_state_names(joints, names);
        return names;
    }

    // 把四个标准状态接口名追加到已有列表，保持与 state_names() 相同的顺序。
    static void append_state_names(
        const JointNames & joints, std::vector<std::string> & names)
    {
        for (const auto & joint : joints) {
            for (const char * field : mit::upper_state_interface_names) {
                names.emplace_back(joint + "/" + field);
            }
        }
    }

    // 按关节名和字段名绑定全部状态接口；句柄可乱序，数量不符、缺失或重复均失败。
    bool bind(
        const std::vector<hardware_interface::LoanedStateInterface> & interfaces,
        const JointNames & joints)
    {
        bound_ = false;
        slots_.fill(0);
        if (interfaces.size() != state_count) {
            return false;
        }
        for (std::size_t joint = 0; joint < JointCount; ++joint) {
            for (std::size_t field = 0; field < field_count; ++field) {
                std::size_t index = 0;
                if (find_unique_interface(
                        interfaces, joints[joint],
                        mit::upper_state_interface_names[field], index) !=
                    InterfaceLookup::Unique) {
                    slots_.fill(0);
                    return false;
                }
                slots_[joint * field_count + field] = index;
            }
        }
        bound_ = true;
        return true;
    }

    void unbind()
    {
        bound_ = false;
        slots_.fill(0);
    }

    // 读取全部关节的位置与速度，并校验反馈年龄与故障码；任一项非法则返回 false
    // 且不改写输出数组。
    bool read(
        const std::vector<hardware_interface::LoanedStateInterface> & interfaces,
        double timeout_s,
        std::array<double, JointCount> & positions,
        std::array<double, JointCount> & velocities) const
    {
        if (!bound_ || interfaces.size() != state_count ||
            !std::isfinite(timeout_s) || timeout_s <= 0.0) {
            return false;
        }
        std::array<double, JointCount> next_positions{};
        std::array<double, JointCount> next_velocities{};
        for (std::size_t joint = 0; joint < JointCount; ++joint) {
            const std::size_t base = joint * field_count;
            if (slots_[base + position] >= interfaces.size() ||
                slots_[base + velocity] >= interfaces.size() ||
                slots_[base + feedback_age] >= interfaces.size() ||
                slots_[base + error_label] >= interfaces.size()) {
                return false;
            }
            const double position_value = interfaces[slots_[base + position]].get_value();
            const double velocity_value = interfaces[slots_[base + velocity]].get_value();
            const double feedback_age_value =
                interfaces[slots_[base + feedback_age]].get_value();
            const double error_label_value =
                interfaces[slots_[base + error_label]].get_value();
            if (!std::isfinite(position_value) || !std::isfinite(velocity_value) ||
                !std::isfinite(feedback_age_value) || feedback_age_value < 0.0 ||
                feedback_age_value > timeout_s ||
                !mit::is_valid_feedback_error_label(error_label_value)) {
                return false;
            }
            next_positions[joint] = position_value;
            next_velocities[joint] = velocity_value;
        }
        positions = next_positions;
        velocities = next_velocities;
        return true;
    }

private:
    enum Field : std::size_t
    {
        position = 0,
        velocity,
        feedback_age,
        error_label,
    };
    static_assert(error_label + 1 == field_count,
        "上层四状态字段数必须与标准状态接口名表一致");

    std::array<std::size_t, state_count> slots_{};
    bool bound_{false};
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__UPPER_JOINT_STATES_HPP_
