#ifndef ENGIBOT_ARM_HARDWARE__CAN_IO_RESULT_HPP_
#define ENGIBOT_ARM_HARDWARE__CAN_IO_RESULT_HPP_

#include <cstdint>

namespace engibot_arm_hardware
{

enum class CanIOResult : std::uint8_t
{
  OK,
  ERROR,
  NO_DATA,
  WOULD_BLOCK,
};

}  // namespace engibot_arm_hardware

#endif  // ENGIBOT_ARM_HARDWARE__CAN_IO_RESULT_HPP_
