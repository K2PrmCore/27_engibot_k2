#include "engibot_arm_hardware/transport/SocketCAN.hpp"

#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <limits>
#include <string>
#include <iostream>
#include <fcntl.h>

namespace {

constexpr canid_t kNormalizedCanIdMask = CAN_EFF_MASK;

uint32_t normalize_can_id(canid_t can_id) {
    return static_cast<uint32_t>(can_id & kNormalizedCanIdMask);
}

bool set_socket_nonblocking(int socket_fd) {
    const int flags = fcntl(socket_fd, F_GETFL, 0);
    if (flags == -1) {
        return false;
    }

    return fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) != -1;
}

}  // namespace


namespace engibot_arm_hardware
{

SocketCAN::SocketCAN(const std::string ifname) : interface_name_(ifname) 
{
    // 检查 ifname 长度
    if (interface_name_.size() >= IFNAMSIZ) {
        throw std::runtime_error("CAN interface name is too long");
    }

    if (!open(ifname)) {
        std::cerr << "Error opening CAN socket." << std::endl;
    }
}

SocketCAN::~SocketCAN()
{
  close();
}

bool SocketCAN::open(const std::string & interface_name)
{

    if (isCanOk()) {
        throw std::runtime_error("Socket already opened");
    }

    setCanState(false);
    ifr_ = {};
    std::strncpy(ifr_.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
    ifr_.ifr_name[IFNAMSIZ - 1] = '\0';

    // 创建套接字
    socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd_ < 0) {
        std::cerr << "Error: Could not create CAN socket. " << strerror(errno) << std::endl;
        setCanState(false);
        close();
        return false;
    }


    // 检查can网口标志
    if (ioctl(socket_fd_, SIOCGIFFLAGS, &ifr_) < 0) {
        std::cerr << "Error: Could not get interface flags for " << interface_name << ". " << strerror(errno) << std::endl;
        setCanState(false);
        close();
        return false;
    }

    bool up_status = (ifr_.ifr_flags & IFF_UP) != 0;

    if (!up_status) {
        // 尝试设置up can网口

        std::cerr << "Error: CAN interface " << interface_name << " is down." << std::endl;

        ifr_.ifr_flags |= IFF_UP;
        if (ioctl(socket_fd_, SIOCSIFFLAGS, &ifr_) < 0) {
            std::cerr << "Error: Could not set interface " << interface_name << " up. " << strerror(errno) << std::endl;
            setCanState(false);
            close();
            return false;
        }
        else{
            std::cout << "Interface " << interface_name << " set to UP." << std::endl;
        }

    }

    // 指定can设备
    if(ioctl(socket_fd_, SIOCGIFINDEX, &ifr_) < 0) {
        std::cerr << "Error: Could not get interface index for " << interface_name << ". " << strerror(errno) << std::endl;
        setCanState(false);
        close();
        return false;
    }

    if(ifr_.ifr_ifindex <= 0) {
        std::cerr << "Error: Invalid interface index for " << interface_name << "." << std::endl;
        setCanState(false);
        close();
        return false;
    }

    // 绑定CAN socket
    addr_.can_family = AF_CAN;
    addr_.can_ifindex = ifr_.ifr_ifindex;

    if (bind(socket_fd_, (struct sockaddr *)&addr_, sizeof(addr_)) < 0) {
        std::cerr << "Error: Could not bind CAN socket. " << strerror(errno) << std::endl;
        close();
        setCanState(false);
        return false;
    }

    if (!set_socket_nonblocking(socket_fd_)) {
        std::cerr << "Error: Could not set CAN socket to non-blocking mode. " << strerror(errno) << std::endl;
        close();
        setCanState(false);
        return false;
    }

    setCanState(true);
    return true;
}

void SocketCAN::close() noexcept
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
  setCanState(false);
}

bool SocketCAN::is_open() const noexcept
{
  return socket_fd_ >= 0;
}

int SocketCAN::native_handle() const noexcept
{
  return socket_fd_;
}

const std::string & SocketCAN::interface_name() const noexcept
{
  return interface_name_;
}

CanIOResult SocketCAN::send(const can_frame & frame)
{
  if (!is_open()) {
    std::cerr << "cannot send: CAN socket is not open" << std::endl;
    return CanIOResult::ERROR;
  }

  if (frame.can_dlc > CAN_MAX_DLEN) {
    std::cerr << "cannot send: classic CAN payload is longer than 8 bytes" << std::endl;
    return CanIOResult::ERROR;
  }

  ssize_t nbytes = -1;
  do {
    nbytes = ::write(socket_fd_, &frame, CAN_MTU);
  } while (nbytes < 0 && errno == EINTR);

if (nbytes == -1) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return CanIOResult::WOULD_BLOCK;
    }
    std::cerr << "Error: Could not send CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
    setCanState(false);
    return CanIOResult::ERROR;
}

  if (nbytes == -1) {
    set_errno_error("write CAN frame");
    return CanIOResult::ERROR;
  }

  if (nbytes != CAN_MTU) {
    std::cerr << "write CAN frame: incomplete frame written" << std::endl;
    return CanIOResult::ERROR;
  }

  return CanIOResult::OK;
}

CanIOResult SocketCAN::receive(can_frame & frame)
{
  if (!is_open()) {
    std::cerr << "Error: CAN socket is not open." << std::endl;
    return CanIOResult::ERROR;
  }

  can_frame latest_frame = {};
  can_frame temp_frame = {};
  bool found_frame = false;
  ssize_t nbytes = 0;
  while(true){
      do {
          nbytes = read(socket_fd_, &temp_frame, sizeof(temp_frame));
      } while (nbytes == -1 && errno == EINTR);

      if (nbytes <= 0) {
          break;
      }

      if(nbytes != sizeof(temp_frame)){
          std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
          setCanState(false);
          return CanIOResult::ERROR;
      }
      latest_frame = temp_frame;
      found_frame = true;
  }

  if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
      setCanState(false);
      return CanIOResult::ERROR;
  }

  if(found_frame){
      frame = latest_frame;
      return CanIOResult::OK;
  }

  return CanIOResult::NO_DATA;
}

CanIOResult SocketCAN::receiveAllUniqueMessages(std::vector<can_frame>& frames) {
    if (!can_is_ok_ || socket_fd_ < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot receive messages." << std::endl;
        return CanIOResult::ERROR;
    }

    frames.clear();
    if(frames.capacity() == 0){
        frames.reserve(32);
    }
    dedupe_frame_indices_.clear();
    if(dedupe_frame_indices_.bucket_count() == 0){
        dedupe_frame_indices_.reserve(32);
    }

    can_frame temp_frame = {};
    bool found_frame = false;
    ssize_t nbytes = 0;
    while(true){
        do {
            nbytes = read(socket_fd_, &temp_frame, sizeof(temp_frame));
        } while (nbytes == -1 && errno == EINTR);

        if (nbytes <= 0) {
            break;
        }

        if(nbytes != sizeof(temp_frame)){
            std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
            setCanState(false);
            return CanIOResult::ERROR;
        }

        const uint32_t can_id = normalize_can_id(temp_frame.can_id);
        auto existing = dedupe_frame_indices_.find(can_id);
        if(existing == dedupe_frame_indices_.end()){
            dedupe_frame_indices_.emplace(can_id, frames.size());
            frames.push_back(temp_frame);
        }
        else{
            frames[existing->second] = temp_frame;
        }
        found_frame = true;
    }

    if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if(!found_frame){
        return CanIOResult::NO_DATA;
    }

    return CanIOResult::OK;
}

CanIOResult SocketCAN::receiveAllMessages(std::vector<can_frame>& frames) {
    if (!can_is_ok_ || socket_fd_ < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot receive messages." << std::endl;
        return CanIOResult::ERROR;
    }

    frames.clear();
    if(frames.capacity() == 0){
        frames.reserve(32);
    }
    can_frame temp_frame = {};
    bool found_frame = false;
    ssize_t nbytes = 0;
    while(true){
        do {
            nbytes = read(socket_fd_, &temp_frame, sizeof(temp_frame));
        } while (nbytes == -1 && errno == EINTR);

        if (nbytes <= 0) {
            break;
        }

        if(nbytes != sizeof(temp_frame)){
            std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
            setCanState(false);
            return CanIOResult::ERROR;
        }
        frames.push_back(temp_frame);
        found_frame = true;
    }

    if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if(!found_frame){
        return CanIOResult::NO_DATA;
    }

    return CanIOResult::OK;
}

void SocketCAN::set_errno_error(const std::string & operation)
{
  const int error_number = errno;
  std::cerr << operation + ": " + std::strerror(error_number) << strerror(errno) << std::endl;
}

bool SocketCAN::isCanOk() {

    if(can_is_ok_ == false) {
        return false;
    }

    // 检查 socket 是否正常
    if(!((socket_fd_ >= 0) && (fcntl(socket_fd_, F_GETFD) != -1 || errno != EBADF))){
        std::cerr << "Error: CAN socket is not valid." << std::endl;
        setCanState(false);
        return false;
    }

    // 检查 can 网口 状态
    if (ioctl(socket_fd_, SIOCGIFFLAGS, &ifr_) < 0) {
        std::cerr << "Error: Could not get interface flags for " << interface_name_ << ". " << strerror(errno) << std::endl;
        setCanState(false);
        return false;
    }

    bool up_status = (ifr_.ifr_flags & IFF_UP) != 0;

    if (!up_status) {
        std::cerr << "Error: CAN interface " << interface_name_ << " is down." << std::endl;
        setCanState(false);
        return false;
    }

    return true;
}

bool SocketCAN::reopen(const std::string & interface_name)
{
    close();
    return open(interface_name);
}

}  // namespace engibot_arm_hardware
