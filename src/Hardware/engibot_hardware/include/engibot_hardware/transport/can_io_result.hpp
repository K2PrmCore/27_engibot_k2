#ifndef ENGIBOT_HARDWARE__CAN_IO_RESULT_HPP_
#define ENGIBOT_HARDWARE__CAN_IO_RESULT_HPP_

#include <cstdint>

namespace engibot_hardware
{

enum class CanIOResult : std::uint8_t
{
  OK,
  ERROR,
  NO_DATA,
  WOULD_BLOCK,
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__CAN_IO_RESULT_HPP_
