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

#include "engibot_arm_hardware/transport/SocketCAN_FD.hpp"

#include <asm/types.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <linux/sockios.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <unistd.h>

#include <fcntl.h>

#include <algorithm>
#include <array>
#include <iostream>
#include <utility>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace engibot_arm_hardware
{

namespace
{

// A burst from several motors can otherwise overflow the relatively small
// default raw-socket queues while the controller manager is being scheduled.
// The kernel doubles SO_RCVBUF/SO_SNDBUF internally, so these values provide
// roughly 2 MiB of receive and 512 KiB of transmit headroom without changing
// the interface qdisc configuration.
constexpr int kSocketReceiveBufferBytes = 1024 * 1024;
constexpr int kSocketSendBufferBytes = 256 * 1024;

/// Create a raw CAN socket with optional CAN-FD support.
int make_can_socket(bool can_fd)
{
  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "socket(PF_CAN, SOCK_RAW, CAN_RAW)");
  }

  // Enable reception of CAN-FD frames if requested.  This does not prevent
  // classic CAN frames — the kernel demuxes by DLC.
  if (can_fd) {
    const int enable = 1;
    if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0) {
      ::close(fd);
      throw std::system_error(
        errno, std::generic_category(),
        "setsockopt(CAN_RAW_FD_FRAMES) — does this interface support CAN-FD?");
    }
  }

  return fd;
}

/// Bind a CAN socket to the given interface name.  Data-frame filters are
/// installed later by MotorSystem once the configured feedback IDs are known.
void bind_can_socket(int fd, const std::string & if_name)
{
  struct ::ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, if_name.c_str(), IFNAMSIZ - 1);
  ifr.ifr_name[IFNAMSIZ - 1] = '\0';

  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    throw std::system_error(
      errno, std::generic_category(),
      "ioctl(SIOCGIFINDEX) for interface " + if_name);
  }
  const int interface_index = ifr.ifr_ifindex;

  if (::ioctl(fd, SIOCGIFFLAGS, &ifr) < 0) {
    throw std::system_error(
      errno, std::generic_category(),
      "ioctl(SIOCGIFFLAGS) for interface " + if_name);
  }
  if ((ifr.ifr_flags & IFF_UP) == 0) {
    throw std::system_error(
      ENETDOWN, std::generic_category(), "CAN interface is down: " + if_name);
  }

  struct ::sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = interface_index;

  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    throw std::system_error(
      errno, std::generic_category(), "bind() to interface " + if_name);
  }
}

}  // anonymous namespace

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

SocketCanBus::SocketCanBus(
  const std::string & interface_name,
  bool can_fd,
  int /*receive_timeout_ms*/)
: interface_name_(interface_name)
  , can_fd_(can_fd)
  , fd_(-1)
{
  if (interface_name_.empty() || interface_name_.size() >= IFNAMSIZ) {
    throw std::invalid_argument("Invalid CAN interface name: " + interface_name_);
  }
  fd_ = make_can_socket(can_fd_);
  try {
    bind_can_socket(fd_, interface_name_);

    // Keep bursts in the kernel until the next control-cycle read.  These are
    // best-effort options: older kernels may clamp them, but failure to set a
    // larger buffer must not prevent a healthy CAN interface from opening.
    (void)::setsockopt(
      fd_, SOL_SOCKET, SO_RCVBUF,
      &kSocketReceiveBufferBytes, sizeof(kSocketReceiveBufferBytes));
    (void)::setsockopt(
      fd_, SOL_SOCKET, SO_SNDBUF,
      &kSocketSendBufferBytes, sizeof(kSocketSendBufferBytes));

    // Ask recvmsg() to report the socket's cumulative receive-queue drop
    // counter. Interface RX dropped does not include a raw socket overflow,
    // so this is required to distinguish USB/CAN loss from an application
    // that did not drain its own queue quickly enough.
    const int report_rx_overflow = 1;
    if (::setsockopt(
        fd_, SOL_SOCKET, SO_RXQ_OVFL,
        &report_rx_overflow, sizeof(report_rx_overflow)) < 0)
    {
      throw std::system_error(errno, std::generic_category(), "setsockopt(SO_RXQ_OVFL)");
    }

    // Receive BUS-OFF/restart error frames. BUS-OFF is surfaced as a socket
    // failure below so MotorSystem can invalidate feedback, close, and reopen
    // after the kernel's restart-ms recovery.
    const can_err_mask_t error_mask = CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
    if (::setsockopt(
        fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
        &error_mask, sizeof(error_mask)) < 0)
    {
      throw std::system_error(errno, std::generic_category(), "setsockopt(CAN_RAW_ERR_FILTER)");
    }

    // Non-blocking mode: idle receive() returns immediately (EAGAIN) instead
    // of blocking the control loop for a SO_RCVTIMEO period.  Keeping the
    // read path non-blocking is what allows the 500 Hz ros2_control loop to
    // stay within its 2 ms budget when the bus is idle.
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
      throw std::system_error(
        errno, std::generic_category(), "fcntl(O_NONBLOCK)");
    }
  } catch (...) {
    ::close(fd_);
    fd_ = -1;
    throw;
  }
}

SocketCanBus::~SocketCanBus()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

// ---------------------------------------------------------------------------
// send
// ---------------------------------------------------------------------------

void SocketCanBus::send(
  std::uint32_t arbitration_id, const std::uint8_t * data, std::size_t len)
{
  if (fd_ < 0) {
    throw std::runtime_error("SocketCAN bus not open");
  }

  if (can_fd_) {
    struct ::canfd_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    frame.can_id = arbitration_id;
    frame.len = static_cast<std::uint8_t>(len);
    // 数据段使用 bitrate switch (dbitrate)，否则 FD 帧的数据段仍跑在仲裁位速率
    // (bitrate)，8 字节命令帧时长从 ~43us 涨到 ~120us，8000 fps 时总线饱和
    // 导致 EAGAIN。达妙固件要求 FD+BRS（candump 显示为 ##1）。
    frame.flags = CANFD_BRS;
    if (len > CANFD_MAX_DLEN) {
      throw std::invalid_argument("CAN-FD data exceeds 64 bytes");
    }
    std::memcpy(frame.data, data, len);

    ssize_t sent;
    do {
      sent = ::write(fd_, &frame, sizeof(frame));
    } while (sent < 0 && errno == EINTR);
    if (sent < 0) {
      // errno 22 / 90 / 95 typically mean the interface only supports classic CAN.
      throw std::system_error(
        errno, std::generic_category(),
        "CAN-FD send failed on interface " + interface_name_);
    }
    if (static_cast<std::size_t>(sent) != sizeof(frame)) {
      throw std::runtime_error(
        "Short write on CAN-FD socket (" + std::to_string(sent) +
        " vs " + std::to_string(sizeof(frame)) + " bytes)");
    }
  } else {
    struct ::can_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    frame.can_id = arbitration_id;
    frame.can_dlc = static_cast<std::uint8_t>(len);
    if (len > CAN_MAX_DLEN) {
      throw std::invalid_argument("CAN data exceeds 8 bytes");
    }
    std::memcpy(frame.data, data, len);

    ssize_t sent;
    do {
      sent = ::write(fd_, &frame, sizeof(frame));
    } while (sent < 0 && errno == EINTR);
    if (sent < 0) {
      throw std::system_error(
        errno, std::generic_category(),
        "CAN send failed on interface " + interface_name_);
    }
    if (static_cast<std::size_t>(sent) != sizeof(frame)) {
      throw std::runtime_error(
        "Short write on CAN socket (" + std::to_string(sent) +
        " vs " + std::to_string(sizeof(frame)) + " bytes)");
    }
  }
}

// ---------------------------------------------------------------------------
// receive
// ---------------------------------------------------------------------------

bool SocketCanBus::receive(
  std::uint8_t * data, std::size_t & len, std::uint32_t & arbitration_id)
{
  if (fd_ < 0) {
    throw std::runtime_error("SocketCAN bus not open");
  }

  struct ::canfd_frame frame;
  std::memset(&frame, 0, sizeof(frame));

  struct ::iovec iov;
  iov.iov_base = &frame;
  iov.iov_len = sizeof(frame);
  alignas(struct ::cmsghdr) char control[CMSG_SPACE(sizeof(std::uint32_t))]{};
  struct ::msghdr message;
  std::memset(&message, 0, sizeof(message));
  message.msg_iov = &iov;
  message.msg_iovlen = 1;
  message.msg_control = control;
  message.msg_controllen = sizeof(control);

  ssize_t nbytes;
  do {
    nbytes = ::recvmsg(fd_, &message, 0);
  } while (nbytes < 0 && errno == EINTR);

  if (nbytes < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return false;  // timeout
    }
    throw std::system_error(
      errno, std::generic_category(),
      "recv() on interface " + interface_name_);
  }

  for (auto * cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
    cmsg = CMSG_NXTHDR(&message, cmsg))
  {
    if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_RXQ_OVFL &&
      cmsg->cmsg_len >= CMSG_LEN(sizeof(std::uint32_t)))
    {
      std::memcpy(
        &rx_queue_overflow_count_, CMSG_DATA(cmsg),
        sizeof(rx_queue_overflow_count_));
    }
  }

  const canid_t raw_can_id = frame.can_id;
  if ((raw_can_id & CAN_ERR_FLAG) != 0U) {
    if ((raw_can_id & CAN_ERR_BUSOFF) != 0U) {
      throw std::system_error(
        ENETDOWN, std::generic_category(),
        "SocketCAN reported BUS-OFF on interface " + interface_name_);
    }
    // CAN_ERR_RESTARTED is useful kernel confirmation but carries no motor
    // feedback. Consume it and continue draining the socket.
    len = 0;
    arbitration_id = raw_can_id;
    return true;
  }

  // 只向电机层交付标准数据帧，忽略本机回显、远程帧和扩展帧。
  if ((message.msg_flags & MSG_DONTROUTE) != 0 ||
      (raw_can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) != 0U) {
    len = 0;
    arbitration_id = raw_can_id;
    return true;
  }

  arbitration_id = raw_can_id & CAN_SFF_MASK;

  if (nbytes == static_cast<ssize_t>(sizeof(struct ::canfd_frame))) {
    // CAN-FD frame — nbytes should be sizeof(canfd_frame) ~ 72
    len = frame.len;
  } else if (nbytes == static_cast<ssize_t>(sizeof(struct ::can_frame))) {
    // Classic CAN frame — nbytes should be sizeof(can_frame) ~ 16
    const auto * cf = reinterpret_cast<const struct ::can_frame *>(&frame);
    len = cf->can_dlc;
  } else {
    len = 0;
    // Consume the malformed datagram and let the caller account it. Returning
    // false would incorrectly look like EAGAIN and leave later valid frames
    // for another control cycle.
    arbitration_id = raw_can_id & CAN_SFF_MASK;
    return true;
  }

  if (len > 64) {
    len = 0;
    return true;
  }

  std::memcpy(data, frame.data, len);
  return true;
}

void SocketCanBus::set_receive_filters(
  const std::vector<std::uint32_t> & arbitration_ids)
{
  if (fd_ < 0) {
    throw std::runtime_error("SocketCAN bus not open");
  }

  if (arbitration_ids.empty()) {
    // A zero-length filter list disables data-frame reception. CAN error
    // frames are still governed by CAN_RAW_ERR_FILTER.
    if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0) < 0) {
      throw std::system_error(
        errno, std::generic_category(),
        "setsockopt(CAN_RAW_FILTER) — clear filters");
    }
    return;
  }

  std::vector<struct ::can_filter> filters;
  filters.reserve(arbitration_ids.size());
  for (const auto id : arbitration_ids) {
    if (id > CAN_SFF_MASK) {
      throw std::invalid_argument(
        "SocketCAN receive filter ID exceeds standard CAN range");
    }
    struct ::can_filter filter{};
    filter.can_id = static_cast<canid_t>(id);
    filter.can_mask = CAN_SFF_MASK;
    filters.push_back(filter);
  }

  if (::setsockopt(
      fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
      filters.size() * sizeof(filters.front())) < 0)
  {
    throw std::system_error(
      errno, std::generic_category(),
      "setsockopt(CAN_RAW_FILTER) — install feedback filters");
  }
}


// ---------------------------------------------------------------------------
// 现有硬件层接口适配
// ---------------------------------------------------------------------------

CanIOResult SocketCanBus::send(const can_frame & frame)
{
    if (frame.can_dlc > CAN_MAX_DLEN ||
        (frame.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
        std::cerr << "Invalid motor CAN data frame." << std::endl;
        return CanIOResult::ERROR;
    }

    try {
        send(frame.can_id, frame.data, frame.can_dlc);
        return CanIOResult::OK;
    }
    catch (const std::system_error & e) {
        const int code = e.code().value();
        if (code == EAGAIN || code == EWOULDBLOCK || code == ENOBUFS) {
            return CanIOResult::WOULD_BLOCK;
        }
        std::cerr << "CAN send failed: " << e.what() << std::endl;
        return CanIOResult::ERROR;
    }
    catch (const std::exception & e) {
        std::cerr << "CAN send failed: " << e.what() << std::endl;
        return CanIOResult::ERROR;
    }
}

CanIOResult SocketCanBus::receive_frame(can_frame & frame, bool & valid)
{
    valid = false;
    std::array<std::uint8_t, CANFD_MAX_DLEN> data{};
    std::size_t len = 0;
    std::uint32_t id = 0;

    try {
        if (!receive(data.data(), len, id)) {
            return CanIOResult::NO_DATA;
        }
    }
    catch (const std::exception & e) {
        std::cerr << "CAN receive failed: " << e.what() << std::endl;
        return CanIOResult::ERROR;
    }

    // 其它 FD 协议的长帧或 CAN 错误帧不交给现有电机解析器。
    if (len == 0 || len > CAN_MAX_DLEN ||
        (id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) != 0U) {
        return CanIOResult::OK;
    }

    frame = {};
    frame.can_id = id;
    frame.can_dlc = static_cast<__u8>(len);
    std::copy_n(data.data(), len, frame.data);
    valid = true;
    return CanIOResult::OK;
}

CanIOResult SocketCanBus::receive(can_frame & frame)
{
    bool found_frame = false;
    // 限制单次读取工作量，避免持续总线流量占住控制线程。
    for (std::size_t n = 0; n < 128; ++n) {
        can_frame next_frame{};
        bool valid = false;
        const auto result = receive_frame(next_frame, valid);
        if (result == CanIOResult::ERROR) {
            return result;
        }
        if (result == CanIOResult::NO_DATA) {
            break;
        }
        if (valid) {
            frame = next_frame;
            found_frame = true;
        }
    }
    return found_frame ? CanIOResult::OK : CanIOResult::NO_DATA;
}

CanIOResult SocketCanBus::receive_messages(std::vector<can_frame> & frames, bool unique)
{
    frames.clear();
    if (frames.capacity() == 0) {
        frames.reserve(32);
    }
    if (unique) {
        dedupe_frame_indices_.clear();
        dedupe_frame_indices_.reserve(32);
    }

    for (std::size_t n = 0; n < 128; ++n) {
        can_frame frame{};
        bool valid = false;
        const auto result = receive_frame(frame, valid);
        if (result == CanIOResult::ERROR) {
            return result;
        }
        if (result == CanIOResult::NO_DATA) {
            break;
        }
        if (!valid) {
            continue;
        }

        if (!unique) {
            frames.push_back(frame);
            continue;
        }

        const auto existing = dedupe_frame_indices_.find(frame.can_id);
        if (existing == dedupe_frame_indices_.end()) {
            dedupe_frame_indices_.emplace(frame.can_id, frames.size());
            frames.push_back(frame);
        }
        else {
            frames[existing->second] = frame;
        }
    }
    return frames.empty() ? CanIOResult::NO_DATA : CanIOResult::OK;
}

CanIOResult SocketCanBus::receiveAllMessages(std::vector<can_frame> & frames)
{
    return receive_messages(frames, false);
}

CanIOResult SocketCanBus::receiveAllUniqueMessages(std::vector<can_frame> & frames)
{
    return receive_messages(frames, true);
}

bool SocketCanBus::isCanOk()
{
    if (!is_open()) {
        return false;
    }
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, interface_name_.c_str(), IFNAMSIZ - 1);
    return ::ioctl(fd_, SIOCGIFFLAGS, &ifr) == 0 && (ifr.ifr_flags & IFF_UP) != 0;
}

bool SocketCanBus::reopen(const std::string & interface_name)
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    try {
        SocketCanBus replacement(interface_name, can_fd_);
        std::swap(fd_, replacement.fd_);
        interface_name_ = interface_name;
        rx_queue_overflow_count_ = 0;
        dedupe_frame_indices_.clear();
        return true;
    }
    catch (const std::exception & e) {
        std::cerr << "CAN reopen failed: " << e.what() << std::endl;
        return false;
    }
}

}  // namespace engibot_arm_hardware
