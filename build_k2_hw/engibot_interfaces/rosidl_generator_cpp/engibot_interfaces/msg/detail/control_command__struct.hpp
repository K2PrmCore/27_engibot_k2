// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_HPP_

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
#include "geometry_msgs/msg/detail/twist__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__engibot_interfaces__msg__ControlCommand __attribute__((deprecated))
#else
# define DEPRECATED__engibot_interfaces__msg__ControlCommand __declspec(deprecated)
#endif

namespace engibot_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ControlCommand_
{
  using Type = ControlCommand_<ContainerAllocator>;

  explicit ControlCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    chassis_twist(_init),
    arm_twist(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->manager_session = 0ull;
      this->sequence = 0ull;
      this->authorization_generation = 0ull;
      this->source = "";
      this->swerve_mode = 0;
      this->gimbal_mode = 0;
      this->gimbal_yaw_rate = 0.0;
      this->arm_mode = 0;
      this->gantry_mode = 0;
      this->gantry_vx = 0.0;
      this->gantry_vy = 0.0;
    }
  }

  explicit ControlCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    source(_alloc),
    chassis_twist(_alloc, _init),
    arm_twist(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->manager_session = 0ull;
      this->sequence = 0ull;
      this->authorization_generation = 0ull;
      this->source = "";
      this->swerve_mode = 0;
      this->gimbal_mode = 0;
      this->gimbal_yaw_rate = 0.0;
      this->arm_mode = 0;
      this->gantry_mode = 0;
      this->gantry_vx = 0.0;
      this->gantry_vy = 0.0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _manager_session_type =
    uint64_t;
  _manager_session_type manager_session;
  using _sequence_type =
    uint64_t;
  _sequence_type sequence;
  using _authorization_generation_type =
    uint64_t;
  _authorization_generation_type authorization_generation;
  using _source_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _source_type source;
  using _swerve_mode_type =
    uint8_t;
  _swerve_mode_type swerve_mode;
  using _chassis_twist_type =
    geometry_msgs::msg::Twist_<ContainerAllocator>;
  _chassis_twist_type chassis_twist;
  using _gimbal_mode_type =
    uint8_t;
  _gimbal_mode_type gimbal_mode;
  using _gimbal_yaw_rate_type =
    double;
  _gimbal_yaw_rate_type gimbal_yaw_rate;
  using _arm_mode_type =
    uint8_t;
  _arm_mode_type arm_mode;
  using _arm_twist_type =
    geometry_msgs::msg::Twist_<ContainerAllocator>;
  _arm_twist_type arm_twist;
  using _gantry_mode_type =
    uint8_t;
  _gantry_mode_type gantry_mode;
  using _gantry_vx_type =
    double;
  _gantry_vx_type gantry_vx;
  using _gantry_vy_type =
    double;
  _gantry_vy_type gantry_vy;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__manager_session(
    const uint64_t & _arg)
  {
    this->manager_session = _arg;
    return *this;
  }
  Type & set__sequence(
    const uint64_t & _arg)
  {
    this->sequence = _arg;
    return *this;
  }
  Type & set__authorization_generation(
    const uint64_t & _arg)
  {
    this->authorization_generation = _arg;
    return *this;
  }
  Type & set__source(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->source = _arg;
    return *this;
  }
  Type & set__swerve_mode(
    const uint8_t & _arg)
  {
    this->swerve_mode = _arg;
    return *this;
  }
  Type & set__chassis_twist(
    const geometry_msgs::msg::Twist_<ContainerAllocator> & _arg)
  {
    this->chassis_twist = _arg;
    return *this;
  }
  Type & set__gimbal_mode(
    const uint8_t & _arg)
  {
    this->gimbal_mode = _arg;
    return *this;
  }
  Type & set__gimbal_yaw_rate(
    const double & _arg)
  {
    this->gimbal_yaw_rate = _arg;
    return *this;
  }
  Type & set__arm_mode(
    const uint8_t & _arg)
  {
    this->arm_mode = _arg;
    return *this;
  }
  Type & set__arm_twist(
    const geometry_msgs::msg::Twist_<ContainerAllocator> & _arg)
  {
    this->arm_twist = _arg;
    return *this;
  }
  Type & set__gantry_mode(
    const uint8_t & _arg)
  {
    this->gantry_mode = _arg;
    return *this;
  }
  Type & set__gantry_vx(
    const double & _arg)
  {
    this->gantry_vx = _arg;
    return *this;
  }
  Type & set__gantry_vy(
    const double & _arg)
  {
    this->gantry_vy = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t MODE_DISABLED =
    0u;
  static constexpr uint8_t MODE_HOLD =
    1u;
  static constexpr uint8_t MODE_VELOCITY =
    2u;
  static constexpr uint8_t MODE_GRAVITY =
    3u;
  static constexpr uint8_t MODE_TELEOP =
    4u;
  static constexpr uint8_t MODE_JOINT_FOLLOW =
    5u;

  // pointer types
  using RawPtr =
    engibot_interfaces::msg::ControlCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const engibot_interfaces::msg::ControlCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::ControlCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::ControlCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__engibot_interfaces__msg__ControlCommand
    std::shared_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__engibot_interfaces__msg__ControlCommand
    std::shared_ptr<engibot_interfaces::msg::ControlCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ControlCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->manager_session != other.manager_session) {
      return false;
    }
    if (this->sequence != other.sequence) {
      return false;
    }
    if (this->authorization_generation != other.authorization_generation) {
      return false;
    }
    if (this->source != other.source) {
      return false;
    }
    if (this->swerve_mode != other.swerve_mode) {
      return false;
    }
    if (this->chassis_twist != other.chassis_twist) {
      return false;
    }
    if (this->gimbal_mode != other.gimbal_mode) {
      return false;
    }
    if (this->gimbal_yaw_rate != other.gimbal_yaw_rate) {
      return false;
    }
    if (this->arm_mode != other.arm_mode) {
      return false;
    }
    if (this->arm_twist != other.arm_twist) {
      return false;
    }
    if (this->gantry_mode != other.gantry_mode) {
      return false;
    }
    if (this->gantry_vx != other.gantry_vx) {
      return false;
    }
    if (this->gantry_vy != other.gantry_vy) {
      return false;
    }
    return true;
  }
  bool operator!=(const ControlCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ControlCommand_

// alias to use template instance with default allocator
using ControlCommand =
  engibot_interfaces::msg::ControlCommand_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_DISABLED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_HOLD;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_VELOCITY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_GRAVITY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_TELEOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ControlCommand_<ContainerAllocator>::MODE_JOINT_FOLLOW;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_HPP_
