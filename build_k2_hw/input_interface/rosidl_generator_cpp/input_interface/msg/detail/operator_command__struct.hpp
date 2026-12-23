// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_HPP_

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
// Member 'chassis_twist'
// Member 'arm_twist'
#include "geometry_msgs/msg/detail/twist_stamped__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__input_interface__msg__OperatorCommand __attribute__((deprecated))
#else
# define DEPRECATED__input_interface__msg__OperatorCommand __declspec(deprecated)
#endif

namespace input_interface
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct OperatorCommand_
{
  using Type = OperatorCommand_<ContainerAllocator>;

  explicit OperatorCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    chassis_twist(_init),
    arm_twist(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source = "";
      this->swerve_manual_control = false;
      this->gimbal_manual_control = false;
      this->arm_manual_control = false;
      this->gantry_manual_control = false;
      this->arm_mode = 0;
      this->gimbal_yaw_rate = 0.0;
      this->gantry_vx_ratio = 0.0;
      this->gantry_vy_ratio = 0.0;
      this->sequence = 0ull;
      this->swerve_epoch = 0ull;
      this->gimbal_epoch = 0ull;
      this->arm_epoch = 0ull;
      this->gantry_epoch = 0ull;
    }
  }

  explicit OperatorCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    source(_alloc),
    chassis_twist(_alloc, _init),
    arm_twist(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source = "";
      this->swerve_manual_control = false;
      this->gimbal_manual_control = false;
      this->arm_manual_control = false;
      this->gantry_manual_control = false;
      this->arm_mode = 0;
      this->gimbal_yaw_rate = 0.0;
      this->gantry_vx_ratio = 0.0;
      this->gantry_vy_ratio = 0.0;
      this->sequence = 0ull;
      this->swerve_epoch = 0ull;
      this->gimbal_epoch = 0ull;
      this->arm_epoch = 0ull;
      this->gantry_epoch = 0ull;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _source_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _source_type source;
  using _swerve_manual_control_type =
    bool;
  _swerve_manual_control_type swerve_manual_control;
  using _gimbal_manual_control_type =
    bool;
  _gimbal_manual_control_type gimbal_manual_control;
  using _arm_manual_control_type =
    bool;
  _arm_manual_control_type arm_manual_control;
  using _gantry_manual_control_type =
    bool;
  _gantry_manual_control_type gantry_manual_control;
  using _arm_mode_type =
    uint8_t;
  _arm_mode_type arm_mode;
  using _chassis_twist_type =
    geometry_msgs::msg::TwistStamped_<ContainerAllocator>;
  _chassis_twist_type chassis_twist;
  using _arm_twist_type =
    geometry_msgs::msg::TwistStamped_<ContainerAllocator>;
  _arm_twist_type arm_twist;
  using _gimbal_yaw_rate_type =
    double;
  _gimbal_yaw_rate_type gimbal_yaw_rate;
  using _gantry_vx_ratio_type =
    double;
  _gantry_vx_ratio_type gantry_vx_ratio;
  using _gantry_vy_ratio_type =
    double;
  _gantry_vy_ratio_type gantry_vy_ratio;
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
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__source(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->source = _arg;
    return *this;
  }
  Type & set__swerve_manual_control(
    const bool & _arg)
  {
    this->swerve_manual_control = _arg;
    return *this;
  }
  Type & set__gimbal_manual_control(
    const bool & _arg)
  {
    this->gimbal_manual_control = _arg;
    return *this;
  }
  Type & set__arm_manual_control(
    const bool & _arg)
  {
    this->arm_manual_control = _arg;
    return *this;
  }
  Type & set__gantry_manual_control(
    const bool & _arg)
  {
    this->gantry_manual_control = _arg;
    return *this;
  }
  Type & set__arm_mode(
    const uint8_t & _arg)
  {
    this->arm_mode = _arg;
    return *this;
  }
  Type & set__chassis_twist(
    const geometry_msgs::msg::TwistStamped_<ContainerAllocator> & _arg)
  {
    this->chassis_twist = _arg;
    return *this;
  }
  Type & set__arm_twist(
    const geometry_msgs::msg::TwistStamped_<ContainerAllocator> & _arg)
  {
    this->arm_twist = _arg;
    return *this;
  }
  Type & set__gimbal_yaw_rate(
    const double & _arg)
  {
    this->gimbal_yaw_rate = _arg;
    return *this;
  }
  Type & set__gantry_vx_ratio(
    const double & _arg)
  {
    this->gantry_vx_ratio = _arg;
    return *this;
  }
  Type & set__gantry_vy_ratio(
    const double & _arg)
  {
    this->gantry_vy_ratio = _arg;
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
  static constexpr uint8_t ARM_LOCK =
    0u;
  static constexpr uint8_t ARM_GRAVITY =
    1u;
  static constexpr uint8_t ARM_TELEOP =
    2u;
  static constexpr uint8_t ARM_JOINT_FOLLOW =
    3u;

  // pointer types
  using RawPtr =
    input_interface::msg::OperatorCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const input_interface::msg::OperatorCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::OperatorCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::OperatorCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__input_interface__msg__OperatorCommand
    std::shared_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__input_interface__msg__OperatorCommand
    std::shared_ptr<input_interface::msg::OperatorCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const OperatorCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->source != other.source) {
      return false;
    }
    if (this->swerve_manual_control != other.swerve_manual_control) {
      return false;
    }
    if (this->gimbal_manual_control != other.gimbal_manual_control) {
      return false;
    }
    if (this->arm_manual_control != other.arm_manual_control) {
      return false;
    }
    if (this->gantry_manual_control != other.gantry_manual_control) {
      return false;
    }
    if (this->arm_mode != other.arm_mode) {
      return false;
    }
    if (this->chassis_twist != other.chassis_twist) {
      return false;
    }
    if (this->arm_twist != other.arm_twist) {
      return false;
    }
    if (this->gimbal_yaw_rate != other.gimbal_yaw_rate) {
      return false;
    }
    if (this->gantry_vx_ratio != other.gantry_vx_ratio) {
      return false;
    }
    if (this->gantry_vy_ratio != other.gantry_vy_ratio) {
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
  bool operator!=(const OperatorCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct OperatorCommand_

// alias to use template instance with default allocator
using OperatorCommand =
  input_interface::msg::OperatorCommand_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t OperatorCommand_<ContainerAllocator>::ARM_LOCK;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t OperatorCommand_<ContainerAllocator>::ARM_GRAVITY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t OperatorCommand_<ContainerAllocator>::ARM_TELEOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t OperatorCommand_<ContainerAllocator>::ARM_JOINT_FOLLOW;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_HPP_
