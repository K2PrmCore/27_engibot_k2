// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from engibot_interfaces:msg/KeyboardInput.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__engibot_interfaces__msg__KeyboardInput __attribute__((deprecated))
#else
# define DEPRECATED__engibot_interfaces__msg__KeyboardInput __declspec(deprecated)
#endif

namespace engibot_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct KeyboardInput_
{
  using Type = KeyboardInput_<ContainerAllocator>;

  explicit KeyboardInput_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->is_online = false;
      this->enabled = false;
      this->sa = 0;
      this->sc = 0;
      this->rocker_r = 0;
      this->rocker_r1 = 0;
      this->rocker_l = 0;
      this->rocker_l1 = 0;
      this->operation_seq = 0ull;
      this->disable_seq = 0ull;
      this->enable_seq = 0ull;
    }
  }

  explicit KeyboardInput_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->is_online = false;
      this->enabled = false;
      this->sa = 0;
      this->sc = 0;
      this->rocker_r = 0;
      this->rocker_r1 = 0;
      this->rocker_l = 0;
      this->rocker_l1 = 0;
      this->operation_seq = 0ull;
      this->disable_seq = 0ull;
      this->enable_seq = 0ull;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _is_online_type =
    bool;
  _is_online_type is_online;
  using _enabled_type =
    bool;
  _enabled_type enabled;
  using _sa_type =
    uint8_t;
  _sa_type sa;
  using _sc_type =
    uint8_t;
  _sc_type sc;
  using _rocker_r_type =
    int16_t;
  _rocker_r_type rocker_r;
  using _rocker_r1_type =
    int16_t;
  _rocker_r1_type rocker_r1;
  using _rocker_l_type =
    int16_t;
  _rocker_l_type rocker_l;
  using _rocker_l1_type =
    int16_t;
  _rocker_l1_type rocker_l1;
  using _operation_seq_type =
    uint64_t;
  _operation_seq_type operation_seq;
  using _disable_seq_type =
    uint64_t;
  _disable_seq_type disable_seq;
  using _enable_seq_type =
    uint64_t;
  _enable_seq_type enable_seq;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__is_online(
    const bool & _arg)
  {
    this->is_online = _arg;
    return *this;
  }
  Type & set__enabled(
    const bool & _arg)
  {
    this->enabled = _arg;
    return *this;
  }
  Type & set__sa(
    const uint8_t & _arg)
  {
    this->sa = _arg;
    return *this;
  }
  Type & set__sc(
    const uint8_t & _arg)
  {
    this->sc = _arg;
    return *this;
  }
  Type & set__rocker_r(
    const int16_t & _arg)
  {
    this->rocker_r = _arg;
    return *this;
  }
  Type & set__rocker_r1(
    const int16_t & _arg)
  {
    this->rocker_r1 = _arg;
    return *this;
  }
  Type & set__rocker_l(
    const int16_t & _arg)
  {
    this->rocker_l = _arg;
    return *this;
  }
  Type & set__rocker_l1(
    const int16_t & _arg)
  {
    this->rocker_l1 = _arg;
    return *this;
  }
  Type & set__operation_seq(
    const uint64_t & _arg)
  {
    this->operation_seq = _arg;
    return *this;
  }
  Type & set__disable_seq(
    const uint64_t & _arg)
  {
    this->disable_seq = _arg;
    return *this;
  }
  Type & set__enable_seq(
    const uint64_t & _arg)
  {
    this->enable_seq = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> *;
  using ConstRawPtr =
    const engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__engibot_interfaces__msg__KeyboardInput
    std::shared_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__engibot_interfaces__msg__KeyboardInput
    std::shared_ptr<engibot_interfaces::msg::KeyboardInput_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const KeyboardInput_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->is_online != other.is_online) {
      return false;
    }
    if (this->enabled != other.enabled) {
      return false;
    }
    if (this->sa != other.sa) {
      return false;
    }
    if (this->sc != other.sc) {
      return false;
    }
    if (this->rocker_r != other.rocker_r) {
      return false;
    }
    if (this->rocker_r1 != other.rocker_r1) {
      return false;
    }
    if (this->rocker_l != other.rocker_l) {
      return false;
    }
    if (this->rocker_l1 != other.rocker_l1) {
      return false;
    }
    if (this->operation_seq != other.operation_seq) {
      return false;
    }
    if (this->disable_seq != other.disable_seq) {
      return false;
    }
    if (this->enable_seq != other.enable_seq) {
      return false;
    }
    return true;
  }
  bool operator!=(const KeyboardInput_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct KeyboardInput_

// alias to use template instance with default allocator
using KeyboardInput =
  engibot_interfaces::msg::KeyboardInput_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_HPP_
