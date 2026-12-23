// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from input_interface:msg/EnableCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__input_interface__msg__EnableCommand __attribute__((deprecated))
#else
# define DEPRECATED__input_interface__msg__EnableCommand __declspec(deprecated)
#endif

namespace input_interface
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct EnableCommand_
{
  using Type = EnableCommand_<ContainerAllocator>;

  explicit EnableCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->session = 0ull;
      this->sequence = 0ull;
      this->swerve_epoch = 0ull;
      this->gimbal_epoch = 0ull;
      this->arm_epoch = 0ull;
      this->gantry_epoch = 0ull;
    }
  }

  explicit EnableCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->session = 0ull;
      this->sequence = 0ull;
      this->swerve_epoch = 0ull;
      this->gimbal_epoch = 0ull;
      this->arm_epoch = 0ull;
      this->gantry_epoch = 0ull;
    }
  }

  // field types and members
  using _session_type =
    uint64_t;
  _session_type session;
  using _sequence_type =
    uint64_t;
  _sequence_type sequence;
  using _swerve_epoch_type =
    uint64_t;
  _swerve_epoch_type swerve_epoch;
  using _gimbal_epoch_type =
    uint64_t;
  _gimbal_epoch_type gimbal_epoch;
  using _arm_epoch_type =
    uint64_t;
  _arm_epoch_type arm_epoch;
  using _gantry_epoch_type =
    uint64_t;
  _gantry_epoch_type gantry_epoch;

  // setters for named parameter idiom
  Type & set__session(
    const uint64_t & _arg)
  {
    this->session = _arg;
    return *this;
  }
  Type & set__sequence(
    const uint64_t & _arg)
  {
    this->sequence = _arg;
    return *this;
  }
  Type & set__swerve_epoch(
    const uint64_t & _arg)
  {
    this->swerve_epoch = _arg;
    return *this;
  }
  Type & set__gimbal_epoch(
    const uint64_t & _arg)
  {
    this->gimbal_epoch = _arg;
    return *this;
  }
  Type & set__arm_epoch(
    const uint64_t & _arg)
  {
    this->arm_epoch = _arg;
    return *this;
  }
  Type & set__gantry_epoch(
    const uint64_t & _arg)
  {
    this->gantry_epoch = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    input_interface::msg::EnableCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const input_interface::msg::EnableCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<input_interface::msg::EnableCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<input_interface::msg::EnableCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::EnableCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::EnableCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::EnableCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::EnableCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<input_interface::msg::EnableCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<input_interface::msg::EnableCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__input_interface__msg__EnableCommand
    std::shared_ptr<input_interface::msg::EnableCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__input_interface__msg__EnableCommand
    std::shared_ptr<input_interface::msg::EnableCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const EnableCommand_ & other) const
  {
    if (this->session != other.session) {
      return false;
    }
    if (this->sequence != other.sequence) {
      return false;
    }
    if (this->swerve_epoch != other.swerve_epoch) {
      return false;
    }
    if (this->gimbal_epoch != other.gimbal_epoch) {
      return false;
    }
    if (this->arm_epoch != other.arm_epoch) {
      return false;
    }
    if (this->gantry_epoch != other.gantry_epoch) {
      return false;
    }
    return true;
  }
  bool operator!=(const EnableCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct EnableCommand_

// alias to use template instance with default allocator
using EnableCommand =
  input_interface::msg::EnableCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_HPP_
