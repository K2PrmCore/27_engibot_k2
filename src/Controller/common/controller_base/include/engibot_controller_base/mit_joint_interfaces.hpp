#ifndef ENGIBOT_CONTROLLER_BASE__MIT_JOINT_INTERFACES_HPP_
#define ENGIBOT_CONTROLLER_BASE__MIT_JOINT_INTERFACES_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include "engibot_controller_base/lower_controller_base.hpp"

namespace engibot_controller::mit
{

using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;

enum class Action
{
    Disable,  // 清空输出；各控制器自行决定是否丢弃参考。
    Hold,     // 请求使能但不施加运动或增益。
    Apply,    // 按当前参考与控制律输出。
};

// 单个关节的接口索引；-1 表示该接口尚未绑定，实际值保存在下面的
// JointCommand 与 JointFeedback 中。
struct Joint
{
    struct CommandInterfaces
    {
        int position{-1};
        int velocity{-1};
        int effort{-1};
        int kp{-1};
        int kd{-1};
        int enable{-1};
    };

    struct StateInterfaces
    {
        int position{-1};
        int velocity{-1};
        int effort{-1};
        int feedback_age{-1};
        int error_label{-1};
    };

    std::string name;
    CommandInterfaces command{};
    StateInterfaces state{};
};

// 单个关节实际写入的命令值，enable 写成 1.0 或 0.0。
struct JointCommand
{
    double position{0.0};
    double velocity{0.0};
    double effort{0.0};
    double kp{0.0};
    double kd{0.0};
    bool enable{false};
};

// 单个关节实际读取的反馈值；只请求使能反馈的控制器不改动运动字段。
struct JointFeedback
{
    double position{0.0};
    double velocity{0.0};
    double effort{0.0};
    double feedback_age{0.0};
    double error_label{0.0};
};

// 单个关节反馈的校验结果。
enum class FeedbackState
{
    Invalid,
    Fault,
    Disabled,
    Enabled,
};

inline bool valid_feedback(FeedbackState state)
{
    return state == FeedbackState::Disabled || state == FeedbackState::Enabled;
}

inline constexpr std::array<const char *, 6> command_interface_names{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT,
    "kp",
    "kd",
    "enable",
};

inline constexpr std::array<const char *, 5> full_state_interface_names{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT,
    "feedback_age",
    "error_label",
};

inline constexpr std::array<const char *, 2> enable_state_interface_names{
    "feedback_age",
    "error_label",
};

// 上层控制器读取的四个标准关节状态名。
inline constexpr std::array<const char *, 4> upper_state_interface_names{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    "feedback_age",
    "error_label",
};

inline constexpr char reference_sequence_interface_name[] = "reference_sequence";
inline constexpr char enable_epoch_interface_name[] = "enable_epoch";

// 参考接口统一由业务字段、序号槽、授权代次槽组成。
inline constexpr std::array<const char *, 2> position_velocity_interface_names{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
};
inline constexpr std::array<const char *, 1> effort_interface_names{
    hardware_interface::HW_IF_EFFORT,
};

template<std::size_t FieldCount>
inline void append_joint_reference_names(
    std::vector<std::string> & names,
    const std::string & joint_name,
    const std::array<const char *, FieldCount> & field_names)
{
    for (const char * field_name : field_names) {
        names.emplace_back(joint_name + "/" + field_name);
    }
}

inline void append_reference_metadata(std::vector<std::string> & names)
{
    names.emplace_back(reference_sequence_interface_name);
    names.emplace_back(enable_epoch_interface_name);
}

// DMMotor 通过 error_label 导出 ERR_DISABLE (0) 与 OK_ENABLE (1)。
inline constexpr double feedback_disabled = 0.0;
inline constexpr double feedback_enabled = 1.0;

inline constexpr bool is_valid_feedback_error_label(double error_label) noexcept
{
    return error_label == feedback_disabled || error_label == feedback_enabled;
}

inline bool is_fresh(TimePoint received_at, TimePoint now, double timeout_s)
{
    return received_at != TimePoint{} && received_at <= now &&
        std::chrono::duration<double>(now - received_at).count() <= timeout_s;
}

inline bool valid_interface_index(int index, std::size_t interface_count)
{
    return index >= 0 && static_cast<std::size_t>(index) < interface_count;
}

template <std::size_t JointCount, std::size_t FieldCount>
controller_interface::InterfaceConfiguration make_interface_configuration(
    const std::array<Joint, JointCount> & joints,
    const std::array<const char *, FieldCount> & interface_names)
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    config.names.reserve(joints.size() * interface_names.size());
    for (const auto & joint : joints) {
        for (const char * interface_name : interface_names) {
            config.names.emplace_back(joint.name + "/" + interface_name);
        }
    }
    return config;
}

template <std::size_t JointCount>
void reset_joint_interfaces(std::array<Joint, JointCount> & joints)
{
    for (auto & joint : joints) {
        joint.command = Joint::CommandInterfaces{};
        joint.state = Joint::StateInterfaces{};
    }
}

inline int * state_interface_slot(Joint::StateInterfaces & state, const std::string & field)
{
    if (field == hardware_interface::HW_IF_POSITION) {
        return &state.position;
    }
    if (field == hardware_interface::HW_IF_VELOCITY) {
        return &state.velocity;
    }
    if (field == hardware_interface::HW_IF_EFFORT) {
        return &state.effort;
    }
    if (field == "feedback_age") {
        return &state.feedback_age;
    }
    if (field == "error_label") {
        return &state.error_label;
    }
    return nullptr;
}

template <typename CommandInterfaces, typename StateInterfaces, std::size_t StateFieldCount>
bool bind_joint_interfaces(
    Joint & joint,
    const CommandInterfaces & command_interfaces,
    const StateInterfaces & state_interfaces,
    const std::array<const char *, StateFieldCount> & state_fields,
    std::string & error)
{
    joint.command = Joint::CommandInterfaces{};
    joint.state = Joint::StateInterfaces{};

    const std::array<int *, 6> command_slots{
        &joint.command.position, &joint.command.velocity, &joint.command.effort,
        &joint.command.kp, &joint.command.kd, &joint.command.enable};
    for (std::size_t i = 0; i < command_interface_names.size(); ++i) {
        std::size_t index = 0;
        if (find_unique_interface(command_interfaces, joint.name, command_interface_names[i], index) !=
            InterfaceLookup::Unique)
        {
            error = "接口必须唯一：" + joint.name + "/" +
                command_interface_names[i];
            return false;
        }
        *command_slots[i] = static_cast<int>(index);
    }

    for (const char * field : state_fields) {
        int * slot = state_interface_slot(joint.state, field);
        if (slot == nullptr) {
            error = std::string("未知的状态接口字段：") + field;
            return false;
        }
        std::size_t index = 0;
        if (find_unique_interface(state_interfaces, joint.name, field, index) !=
            InterfaceLookup::Unique)
        {
            error = "接口必须唯一：" + joint.name + "/" + field;
            return false;
        }
        *slot = static_cast<int>(index);
    }
    return true;
}

template <typename CommandInterfaces>
bool write_joint_command(
    CommandInterfaces & command_interfaces,
    const Joint & joint,
    const JointCommand & command)
{
    if (!valid_interface_index(joint.command.position, command_interfaces.size()) ||
        !valid_interface_index(joint.command.velocity, command_interfaces.size()) ||
        !valid_interface_index(joint.command.effort, command_interfaces.size()) ||
        !valid_interface_index(joint.command.kp, command_interfaces.size()) ||
        !valid_interface_index(joint.command.kd, command_interfaces.size()) ||
        !valid_interface_index(joint.command.enable, command_interfaces.size()))
    {
        return false;
    }
    command_interfaces[static_cast<std::size_t>(joint.command.position)].set_value(
        command.position);
    command_interfaces[static_cast<std::size_t>(joint.command.velocity)].set_value(
        command.velocity);
    command_interfaces[static_cast<std::size_t>(joint.command.effort)].set_value(
        command.effort);
    command_interfaces[static_cast<std::size_t>(joint.command.kp)].set_value(command.kp);
    command_interfaces[static_cast<std::size_t>(joint.command.kd)].set_value(command.kd);
    command_interfaces[static_cast<std::size_t>(joint.command.enable)].set_value(
        command.enable ? 1.0 : 0.0);
    return true;
}

template <typename StateInterfaces>
FeedbackState read_enable_feedback(
    const StateInterfaces & state_interfaces,
    const Joint & joint,
    double feedback_timeout_s,
    JointFeedback & feedback)
{
    if (!valid_interface_index(joint.state.feedback_age, state_interfaces.size()) ||
        !valid_interface_index(joint.state.error_label, state_interfaces.size()))
    {
        return FeedbackState::Invalid;
    }
    const double feedback_age_s =
        state_interfaces[static_cast<std::size_t>(joint.state.feedback_age)].get_value();
    const double error_label =
        state_interfaces[static_cast<std::size_t>(joint.state.error_label)].get_value();
    if (!std::isfinite(feedback_age_s) || feedback_age_s < 0.0 ||
        feedback_age_s > feedback_timeout_s || !std::isfinite(error_label))
    {
        return FeedbackState::Invalid;
    }
    feedback.feedback_age = feedback_age_s;
    feedback.error_label = error_label;
    if (!is_valid_feedback_error_label(error_label)) {
        return FeedbackState::Fault;
    }
    return error_label == feedback_enabled ?
        FeedbackState::Enabled : FeedbackState::Disabled;
}

template <typename StateInterfaces>
FeedbackState read_feedback(
    const StateInterfaces & state_interfaces,
    const Joint & joint,
    double feedback_timeout_s,
    JointFeedback & feedback)
{
    if (!valid_interface_index(joint.state.position, state_interfaces.size()) ||
        !valid_interface_index(joint.state.velocity, state_interfaces.size()) ||
        !valid_interface_index(joint.state.effort, state_interfaces.size()))
    {
        return FeedbackState::Invalid;
    }
    const double position =
        state_interfaces[static_cast<std::size_t>(joint.state.position)].get_value();
    const double velocity =
        state_interfaces[static_cast<std::size_t>(joint.state.velocity)].get_value();
    const double effort =
        state_interfaces[static_cast<std::size_t>(joint.state.effort)].get_value();
    if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(effort)) {
        return FeedbackState::Invalid;
    }
    // 运动量非法时 Invalid 优先于使能反馈分类。
    const auto state = read_enable_feedback(
        state_interfaces, joint, feedback_timeout_s, feedback);
    if (state == FeedbackState::Invalid) {
        return FeedbackState::Invalid;
    }
    feedback.position = position;
    feedback.velocity = velocity;
    feedback.effort = effort;
    return state;
}

}  // namespace engibot_controller::mit

#endif  // ENGIBOT_CONTROLLER_BASE__MIT_JOINT_INTERFACES_HPP_
