// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__BUILDER_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "engibot_interfaces/msg/detail/control_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace engibot_interfaces
{

namespace msg
{

namespace builder
{

class Init_ControlCommand_gantry_vy
{
public:
  explicit Init_ControlCommand_gantry_vy(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  ::engibot_interfaces::msg::ControlCommand gantry_vy(::engibot_interfaces::msg::ControlCommand::_gantry_vy_type arg)
  {
    msg_.gantry_vy = std::move(arg);
    return std::move(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_gantry_vx
{
public:
  explicit Init_ControlCommand_gantry_vx(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_gantry_vy gantry_vx(::engibot_interfaces::msg::ControlCommand::_gantry_vx_type arg)
  {
    msg_.gantry_vx = std::move(arg);
    return Init_ControlCommand_gantry_vy(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_gantry_mode
{
public:
  explicit Init_ControlCommand_gantry_mode(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_gantry_vx gantry_mode(::engibot_interfaces::msg::ControlCommand::_gantry_mode_type arg)
  {
    msg_.gantry_mode = std::move(arg);
    return Init_ControlCommand_gantry_vx(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_arm_twist
{
public:
  explicit Init_ControlCommand_arm_twist(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_gantry_mode arm_twist(::engibot_interfaces::msg::ControlCommand::_arm_twist_type arg)
  {
    msg_.arm_twist = std::move(arg);
    return Init_ControlCommand_gantry_mode(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_arm_mode
{
public:
  explicit Init_ControlCommand_arm_mode(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_arm_twist arm_mode(::engibot_interfaces::msg::ControlCommand::_arm_mode_type arg)
  {
    msg_.arm_mode = std::move(arg);
    return Init_ControlCommand_arm_twist(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_gimbal_yaw_rate
{
public:
  explicit Init_ControlCommand_gimbal_yaw_rate(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_arm_mode gimbal_yaw_rate(::engibot_interfaces::msg::ControlCommand::_gimbal_yaw_rate_type arg)
  {
    msg_.gimbal_yaw_rate = std::move(arg);
    return Init_ControlCommand_arm_mode(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_gimbal_mode
{
public:
  explicit Init_ControlCommand_gimbal_mode(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_gimbal_yaw_rate gimbal_mode(::engibot_interfaces::msg::ControlCommand::_gimbal_mode_type arg)
  {
    msg_.gimbal_mode = std::move(arg);
    return Init_ControlCommand_gimbal_yaw_rate(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_chassis_twist
{
public:
  explicit Init_ControlCommand_chassis_twist(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_gimbal_mode chassis_twist(::engibot_interfaces::msg::ControlCommand::_chassis_twist_type arg)
  {
    msg_.chassis_twist = std::move(arg);
    return Init_ControlCommand_gimbal_mode(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_swerve_mode
{
public:
  explicit Init_ControlCommand_swerve_mode(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_chassis_twist swerve_mode(::engibot_interfaces::msg::ControlCommand::_swerve_mode_type arg)
  {
    msg_.swerve_mode = std::move(arg);
    return Init_ControlCommand_chassis_twist(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_source
{
public:
  explicit Init_ControlCommand_source(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_swerve_mode source(::engibot_interfaces::msg::ControlCommand::_source_type arg)
  {
    msg_.source = std::move(arg);
    return Init_ControlCommand_swerve_mode(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_authorization_generation
{
public:
  explicit Init_ControlCommand_authorization_generation(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_source authorization_generation(::engibot_interfaces::msg::ControlCommand::_authorization_generation_type arg)
  {
    msg_.authorization_generation = std::move(arg);
    return Init_ControlCommand_source(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_sequence
{
public:
  explicit Init_ControlCommand_sequence(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_authorization_generation sequence(::engibot_interfaces::msg::ControlCommand::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_ControlCommand_authorization_generation(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_manager_session
{
public:
  explicit Init_ControlCommand_manager_session(::engibot_interfaces::msg::ControlCommand & msg)
  : msg_(msg)
  {}
  Init_ControlCommand_sequence manager_session(::engibot_interfaces::msg::ControlCommand::_manager_session_type arg)
  {
    msg_.manager_session = std::move(arg);
    return Init_ControlCommand_sequence(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

class Init_ControlCommand_header
{
public:
  Init_ControlCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ControlCommand_manager_session header(::engibot_interfaces::msg::ControlCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ControlCommand_manager_session(msg_);
  }

private:
  ::engibot_interfaces::msg::ControlCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::engibot_interfaces::msg::ControlCommand>()
{
  return engibot_interfaces::msg::builder::Init_ControlCommand_header();
}

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__BUILDER_HPP_
