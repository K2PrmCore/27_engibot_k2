// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__BUILDER_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "input_interface/msg/detail/operator_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace input_interface
{

namespace msg
{

namespace builder
{

class Init_OperatorCommand_gantry_epoch
{
public:
  explicit Init_OperatorCommand_gantry_epoch(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  ::input_interface::msg::OperatorCommand gantry_epoch(::input_interface::msg::OperatorCommand::_gantry_epoch_type arg)
  {
    msg_.gantry_epoch = std::move(arg);
    return std::move(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_arm_epoch
{
public:
  explicit Init_OperatorCommand_arm_epoch(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gantry_epoch arm_epoch(::input_interface::msg::OperatorCommand::_arm_epoch_type arg)
  {
    msg_.arm_epoch = std::move(arg);
    return Init_OperatorCommand_gantry_epoch(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gimbal_epoch
{
public:
  explicit Init_OperatorCommand_gimbal_epoch(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_arm_epoch gimbal_epoch(::input_interface::msg::OperatorCommand::_gimbal_epoch_type arg)
  {
    msg_.gimbal_epoch = std::move(arg);
    return Init_OperatorCommand_arm_epoch(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_swerve_epoch
{
public:
  explicit Init_OperatorCommand_swerve_epoch(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gimbal_epoch swerve_epoch(::input_interface::msg::OperatorCommand::_swerve_epoch_type arg)
  {
    msg_.swerve_epoch = std::move(arg);
    return Init_OperatorCommand_gimbal_epoch(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_sequence
{
public:
  explicit Init_OperatorCommand_sequence(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_swerve_epoch sequence(::input_interface::msg::OperatorCommand::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_OperatorCommand_swerve_epoch(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gantry_vy_ratio
{
public:
  explicit Init_OperatorCommand_gantry_vy_ratio(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_sequence gantry_vy_ratio(::input_interface::msg::OperatorCommand::_gantry_vy_ratio_type arg)
  {
    msg_.gantry_vy_ratio = std::move(arg);
    return Init_OperatorCommand_sequence(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gantry_vx_ratio
{
public:
  explicit Init_OperatorCommand_gantry_vx_ratio(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gantry_vy_ratio gantry_vx_ratio(::input_interface::msg::OperatorCommand::_gantry_vx_ratio_type arg)
  {
    msg_.gantry_vx_ratio = std::move(arg);
    return Init_OperatorCommand_gantry_vy_ratio(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gimbal_yaw_rate
{
public:
  explicit Init_OperatorCommand_gimbal_yaw_rate(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gantry_vx_ratio gimbal_yaw_rate(::input_interface::msg::OperatorCommand::_gimbal_yaw_rate_type arg)
  {
    msg_.gimbal_yaw_rate = std::move(arg);
    return Init_OperatorCommand_gantry_vx_ratio(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_arm_twist
{
public:
  explicit Init_OperatorCommand_arm_twist(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gimbal_yaw_rate arm_twist(::input_interface::msg::OperatorCommand::_arm_twist_type arg)
  {
    msg_.arm_twist = std::move(arg);
    return Init_OperatorCommand_gimbal_yaw_rate(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_chassis_twist
{
public:
  explicit Init_OperatorCommand_chassis_twist(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_arm_twist chassis_twist(::input_interface::msg::OperatorCommand::_chassis_twist_type arg)
  {
    msg_.chassis_twist = std::move(arg);
    return Init_OperatorCommand_arm_twist(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_arm_mode
{
public:
  explicit Init_OperatorCommand_arm_mode(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_chassis_twist arm_mode(::input_interface::msg::OperatorCommand::_arm_mode_type arg)
  {
    msg_.arm_mode = std::move(arg);
    return Init_OperatorCommand_chassis_twist(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gantry_manual_control
{
public:
  explicit Init_OperatorCommand_gantry_manual_control(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_arm_mode gantry_manual_control(::input_interface::msg::OperatorCommand::_gantry_manual_control_type arg)
  {
    msg_.gantry_manual_control = std::move(arg);
    return Init_OperatorCommand_arm_mode(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_arm_manual_control
{
public:
  explicit Init_OperatorCommand_arm_manual_control(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gantry_manual_control arm_manual_control(::input_interface::msg::OperatorCommand::_arm_manual_control_type arg)
  {
    msg_.arm_manual_control = std::move(arg);
    return Init_OperatorCommand_gantry_manual_control(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_gimbal_manual_control
{
public:
  explicit Init_OperatorCommand_gimbal_manual_control(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_arm_manual_control gimbal_manual_control(::input_interface::msg::OperatorCommand::_gimbal_manual_control_type arg)
  {
    msg_.gimbal_manual_control = std::move(arg);
    return Init_OperatorCommand_arm_manual_control(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_swerve_manual_control
{
public:
  explicit Init_OperatorCommand_swerve_manual_control(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_gimbal_manual_control swerve_manual_control(::input_interface::msg::OperatorCommand::_swerve_manual_control_type arg)
  {
    msg_.swerve_manual_control = std::move(arg);
    return Init_OperatorCommand_gimbal_manual_control(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_source
{
public:
  explicit Init_OperatorCommand_source(::input_interface::msg::OperatorCommand & msg)
  : msg_(msg)
  {}
  Init_OperatorCommand_swerve_manual_control source(::input_interface::msg::OperatorCommand::_source_type arg)
  {
    msg_.source = std::move(arg);
    return Init_OperatorCommand_swerve_manual_control(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

class Init_OperatorCommand_header
{
public:
  Init_OperatorCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_OperatorCommand_source header(::input_interface::msg::OperatorCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_OperatorCommand_source(msg_);
  }

private:
  ::input_interface::msg::OperatorCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::input_interface::msg::OperatorCommand>()
{
  return input_interface::msg::builder::Init_OperatorCommand_header();
}

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__BUILDER_HPP_
