// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from input_interface:msg/EnableCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__BUILDER_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "input_interface/msg/detail/enable_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace input_interface
{

namespace msg
{

namespace builder
{

class Init_EnableCommand_gantry_epoch
{
public:
  explicit Init_EnableCommand_gantry_epoch(::input_interface::msg::EnableCommand & msg)
  : msg_(msg)
  {}
  ::input_interface::msg::EnableCommand gantry_epoch(::input_interface::msg::EnableCommand::_gantry_epoch_type arg)
  {
    msg_.gantry_epoch = std::move(arg);
    return std::move(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

class Init_EnableCommand_arm_epoch
{
public:
  explicit Init_EnableCommand_arm_epoch(::input_interface::msg::EnableCommand & msg)
  : msg_(msg)
  {}
  Init_EnableCommand_gantry_epoch arm_epoch(::input_interface::msg::EnableCommand::_arm_epoch_type arg)
  {
    msg_.arm_epoch = std::move(arg);
    return Init_EnableCommand_gantry_epoch(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

class Init_EnableCommand_gimbal_epoch
{
public:
  explicit Init_EnableCommand_gimbal_epoch(::input_interface::msg::EnableCommand & msg)
  : msg_(msg)
  {}
  Init_EnableCommand_arm_epoch gimbal_epoch(::input_interface::msg::EnableCommand::_gimbal_epoch_type arg)
  {
    msg_.gimbal_epoch = std::move(arg);
    return Init_EnableCommand_arm_epoch(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

class Init_EnableCommand_swerve_epoch
{
public:
  explicit Init_EnableCommand_swerve_epoch(::input_interface::msg::EnableCommand & msg)
  : msg_(msg)
  {}
  Init_EnableCommand_gimbal_epoch swerve_epoch(::input_interface::msg::EnableCommand::_swerve_epoch_type arg)
  {
    msg_.swerve_epoch = std::move(arg);
    return Init_EnableCommand_gimbal_epoch(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

class Init_EnableCommand_sequence
{
public:
  explicit Init_EnableCommand_sequence(::input_interface::msg::EnableCommand & msg)
  : msg_(msg)
  {}
  Init_EnableCommand_swerve_epoch sequence(::input_interface::msg::EnableCommand::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_EnableCommand_swerve_epoch(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

class Init_EnableCommand_session
{
public:
  Init_EnableCommand_session()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_EnableCommand_sequence session(::input_interface::msg::EnableCommand::_session_type arg)
  {
    msg_.session = std::move(arg);
    return Init_EnableCommand_sequence(msg_);
  }

private:
  ::input_interface::msg::EnableCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::input_interface::msg::EnableCommand>()
{
  return input_interface::msg::builder::Init_EnableCommand_session();
}

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__BUILDER_HPP_
