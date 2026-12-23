// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from engibot_interfaces:msg/KeyboardInput.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "engibot_interfaces/msg/detail/keyboard_input__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace engibot_interfaces
{

namespace msg
{

namespace builder
{

class Init_KeyboardInput_enable_seq
{
public:
  explicit Init_KeyboardInput_enable_seq(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  ::engibot_interfaces::msg::KeyboardInput enable_seq(::engibot_interfaces::msg::KeyboardInput::_enable_seq_type arg)
  {
    msg_.enable_seq = std::move(arg);
    return std::move(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_disable_seq
{
public:
  explicit Init_KeyboardInput_disable_seq(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_enable_seq disable_seq(::engibot_interfaces::msg::KeyboardInput::_disable_seq_type arg)
  {
    msg_.disable_seq = std::move(arg);
    return Init_KeyboardInput_enable_seq(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_operation_seq
{
public:
  explicit Init_KeyboardInput_operation_seq(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_disable_seq operation_seq(::engibot_interfaces::msg::KeyboardInput::_operation_seq_type arg)
  {
    msg_.operation_seq = std::move(arg);
    return Init_KeyboardInput_disable_seq(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_l1
{
public:
  explicit Init_KeyboardInput_rocker_l1(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_operation_seq rocker_l1(::engibot_interfaces::msg::KeyboardInput::_rocker_l1_type arg)
  {
    msg_.rocker_l1 = std::move(arg);
    return Init_KeyboardInput_operation_seq(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_l
{
public:
  explicit Init_KeyboardInput_rocker_l(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_l1 rocker_l(::engibot_interfaces::msg::KeyboardInput::_rocker_l_type arg)
  {
    msg_.rocker_l = std::move(arg);
    return Init_KeyboardInput_rocker_l1(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_r1
{
public:
  explicit Init_KeyboardInput_rocker_r1(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_l rocker_r1(::engibot_interfaces::msg::KeyboardInput::_rocker_r1_type arg)
  {
    msg_.rocker_r1 = std::move(arg);
    return Init_KeyboardInput_rocker_l(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_r
{
public:
  explicit Init_KeyboardInput_rocker_r(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_r1 rocker_r(::engibot_interfaces::msg::KeyboardInput::_rocker_r_type arg)
  {
    msg_.rocker_r = std::move(arg);
    return Init_KeyboardInput_rocker_r1(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_sc
{
public:
  explicit Init_KeyboardInput_sc(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_r sc(::engibot_interfaces::msg::KeyboardInput::_sc_type arg)
  {
    msg_.sc = std::move(arg);
    return Init_KeyboardInput_rocker_r(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_sa
{
public:
  explicit Init_KeyboardInput_sa(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_sc sa(::engibot_interfaces::msg::KeyboardInput::_sa_type arg)
  {
    msg_.sa = std::move(arg);
    return Init_KeyboardInput_sc(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_enabled
{
public:
  explicit Init_KeyboardInput_enabled(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_sa enabled(::engibot_interfaces::msg::KeyboardInput::_enabled_type arg)
  {
    msg_.enabled = std::move(arg);
    return Init_KeyboardInput_sa(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_is_online
{
public:
  explicit Init_KeyboardInput_is_online(::engibot_interfaces::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_enabled is_online(::engibot_interfaces::msg::KeyboardInput::_is_online_type arg)
  {
    msg_.is_online = std::move(arg);
    return Init_KeyboardInput_enabled(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_header
{
public:
  Init_KeyboardInput_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_KeyboardInput_is_online header(::engibot_interfaces::msg::KeyboardInput::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_KeyboardInput_is_online(msg_);
  }

private:
  ::engibot_interfaces::msg::KeyboardInput msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::engibot_interfaces::msg::KeyboardInput>()
{
  return engibot_interfaces::msg::builder::Init_KeyboardInput_header();
}

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_
