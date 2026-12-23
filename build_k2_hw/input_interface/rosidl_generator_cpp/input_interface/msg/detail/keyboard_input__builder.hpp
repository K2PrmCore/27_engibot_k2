// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from input_interface:msg/KeyboardInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "input_interface/msg/detail/keyboard_input__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace input_interface
{

namespace msg
{

namespace builder
{

class Init_KeyboardInput_enable_seq
{
public:
  explicit Init_KeyboardInput_enable_seq(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  ::input_interface::msg::KeyboardInput enable_seq(::input_interface::msg::KeyboardInput::_enable_seq_type arg)
  {
    msg_.enable_seq = std::move(arg);
    return std::move(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_disable_seq
{
public:
  explicit Init_KeyboardInput_disable_seq(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_enable_seq disable_seq(::input_interface::msg::KeyboardInput::_disable_seq_type arg)
  {
    msg_.disable_seq = std::move(arg);
    return Init_KeyboardInput_enable_seq(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_operation_seq
{
public:
  explicit Init_KeyboardInput_operation_seq(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_disable_seq operation_seq(::input_interface::msg::KeyboardInput::_operation_seq_type arg)
  {
    msg_.operation_seq = std::move(arg);
    return Init_KeyboardInput_disable_seq(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_l1
{
public:
  explicit Init_KeyboardInput_rocker_l1(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_operation_seq rocker_l1(::input_interface::msg::KeyboardInput::_rocker_l1_type arg)
  {
    msg_.rocker_l1 = std::move(arg);
    return Init_KeyboardInput_operation_seq(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_l
{
public:
  explicit Init_KeyboardInput_rocker_l(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_l1 rocker_l(::input_interface::msg::KeyboardInput::_rocker_l_type arg)
  {
    msg_.rocker_l = std::move(arg);
    return Init_KeyboardInput_rocker_l1(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_r1
{
public:
  explicit Init_KeyboardInput_rocker_r1(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_l rocker_r1(::input_interface::msg::KeyboardInput::_rocker_r1_type arg)
  {
    msg_.rocker_r1 = std::move(arg);
    return Init_KeyboardInput_rocker_l(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_rocker_r
{
public:
  explicit Init_KeyboardInput_rocker_r(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_r1 rocker_r(::input_interface::msg::KeyboardInput::_rocker_r_type arg)
  {
    msg_.rocker_r = std::move(arg);
    return Init_KeyboardInput_rocker_r1(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_sc
{
public:
  explicit Init_KeyboardInput_sc(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_rocker_r sc(::input_interface::msg::KeyboardInput::_sc_type arg)
  {
    msg_.sc = std::move(arg);
    return Init_KeyboardInput_rocker_r(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_sa
{
public:
  explicit Init_KeyboardInput_sa(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_sc sa(::input_interface::msg::KeyboardInput::_sa_type arg)
  {
    msg_.sa = std::move(arg);
    return Init_KeyboardInput_sc(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_enabled
{
public:
  explicit Init_KeyboardInput_enabled(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_sa enabled(::input_interface::msg::KeyboardInput::_enabled_type arg)
  {
    msg_.enabled = std::move(arg);
    return Init_KeyboardInput_sa(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_is_online
{
public:
  explicit Init_KeyboardInput_is_online(::input_interface::msg::KeyboardInput & msg)
  : msg_(msg)
  {}
  Init_KeyboardInput_enabled is_online(::input_interface::msg::KeyboardInput::_is_online_type arg)
  {
    msg_.is_online = std::move(arg);
    return Init_KeyboardInput_enabled(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

class Init_KeyboardInput_header
{
public:
  Init_KeyboardInput_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_KeyboardInput_is_online header(::input_interface::msg::KeyboardInput::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_KeyboardInput_is_online(msg_);
  }

private:
  ::input_interface::msg::KeyboardInput msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::input_interface::msg::KeyboardInput>()
{
  return input_interface::msg::builder::Init_KeyboardInput_header();
}

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__BUILDER_HPP_
