// Copyright 2025 ros2_control Damiao SocketCAN authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ENGIBOT_ARM_HARDWARE__SOCKETCAN_FD_HPP_
#define ENGIBOT_ARM_HARDWARE__SOCKETCAN_FD_HPP_

#include "engibot_arm_hardware/transport/can_io_result.hpp"

#include <cstddef>
#include <cstdint>
#include <linux/can.h>
#include <unordered_map>
#include <memory>
#include <string>
#include <vector>


namespace engibot_arm_hardware
{

/**
 * @brief RAII wrapper around a single Linux SocketCAN raw socket.
 *
 * Supports both classic CAN (can_frame) and CAN-FD (canfd_frame).
 * The socket is opened in the constructor and closed in the destructor.
 * The socket is bound to a specific CAN interface (e.g. "vcan0", "can0").
 *
 * The socket is non-blocking: receive() never blocks the caller.
 */
class SocketCanBus
{
public:
  /// Open and bind to @p interface_name.
  /// @param can_fd If true, enable CAN-FD frame support on the socket.
  ///               Default true means we're capable of receiving FD frames.
  /// @param receive_timeout_ms Retained for API compatibility.  The socket is
  ///               opened O_NONBLOCK, so this timeout is not applied — idle
  ///               reads return immediately instead of blocking the control loop.
  /// @throws std::system_error on socket/bind failure.
  explicit SocketCanBus(
    const std::string & interface_name,
    bool can_fd = true,
    int receive_timeout_ms = 10);

  /// Non-copyable, non-movable.
  SocketCanBus(const SocketCanBus &) = delete;
  SocketCanBus & operator=(const SocketCanBus &) = delete;
  SocketCanBus(SocketCanBus &&) = delete;
  SocketCanBus & operator=(SocketCanBus &&) = delete;

  /// Close the socket.
  ~SocketCanBus();

  /// Return the interface name this bus is bound to.
  const std::string & interface_name() const noexcept {return interface_name_;}

  /// Return true if CAN-FD is enabled.
  bool can_fd() const noexcept {return can_fd_;}

  /// Send an @p arbitration_id with @p data payload.
  /// @throws std::system_error on write error.
  /// @throws std::runtime_error if CAN-FD mode is requested on a classic-only
  ///         interface (errno 22/90/95 on send).
  void send(std::uint32_t arbitration_id, const std::uint8_t * data, std::size_t len);

  /// Non-blocking receive.  Returns true and fills @p data / @p len / @p arbitration_id
  /// on success.  Returns false immediately when no frame is ready (EAGAIN).
  /// @param data buffer (must be at least 64 bytes for CAN-FD payload).
  /// @param len [out] received payload length.
  /// @param arbitration_id [out] received CAN arbitration ID.
  /// @throws std::system_error on recv error.
  bool receive(
    std::uint8_t * data, std::size_t & len,
    std::uint32_t & arbitration_id);

  /// Restrict reception to the supplied standard CAN arbitration IDs.
  ///
  /// SocketCAN performs this filtering in the kernel, before frames enter the
  /// socket receive queue.  This is important on a shared high-rate bus: the
  /// ros2_control thread should not have to drain command/diagnostic traffic
  /// belonging to other devices before it can see motor feedback.  CAN error
  /// frames configured by the constructor remain enabled independently.
  /// Passing an empty list disables data-frame reception (useful for a
  /// dedicated transmit-only socket).
  void set_receive_filters(const std::vector<std::uint32_t> & arbitration_ids);

  /// Return the raw file descriptor (for poll/epoll integration).
  int native_handle() const noexcept {return fd_;}

  /// Return true if the socket is open.
  bool is_open() const noexcept {return fd_ >= 0;}

  /// Cumulative packets dropped from this raw socket's receive queue as
  /// reported by Linux SO_RXQ_OVFL ancillary data.
  std::uint32_t rx_queue_overflow_count() const noexcept
  {
    return rx_queue_overflow_count_;
  }

  // 兼容现有硬件层：can_frame 只作为最多八字节的协议数据容器。
  // 线上实际发送格式由 can_fd_ 决定，FD 模式使用 FD + BRS。
  CanIOResult send(const can_frame & frame);
  CanIOResult receive(can_frame & frame);
  CanIOResult receiveAllMessages(std::vector<can_frame> & frames);
  CanIOResult receiveAllUniqueMessages(std::vector<can_frame> & frames);
  bool isCanOk();
  bool reopen(const std::string & interface_name);

private:
  // OK 表示消费了一帧，valid 表示该帧可交给八字节电机协议解析器。
  CanIOResult receive_frame(can_frame & frame, bool & valid);
  CanIOResult receive_messages(std::vector<can_frame> & frames, bool unique);

  std::unordered_map<std::uint32_t, std::size_t> dedupe_frame_indices_;
  std::string interface_name_;
  bool can_fd_;
  int fd_;
  std::uint32_t rx_queue_overflow_count_{0};
};

}  // namespace engibot_arm_hardware

#endif  // ENGIBOT_ARM_HARDWARE__SOCKETCAN_FD_HPP_
