#include "engibot_hardware/transport/socket_can_fd.hpp"

#include <asm/types.h>
#include <fcntl.h>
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

#include <cerrno>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace engibot_hardware
{

namespace
{

constexpr int kSocketReceiveBufferBytes = 1024 * 1024;
constexpr int kSocketSendBufferBytes = 256 * 1024;

int make_can_fd_socket()
{
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        throw std::system_error(
            errno, std::generic_category(), "socket(PF_CAN, SOCK_RAW, CAN_RAW)");
    }
    const int enable = 1;
    if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0) {
        ::close(fd);
        throw std::system_error(
            errno, std::generic_category(),
            "setsockopt(CAN_RAW_FD_FRAMES) 失败 — 该接口是否支持 CAN-FD？");
    }
    return fd;
}

void bind_can_socket(int fd, const std::string & can_port)
{
    struct ::ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_port.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        throw std::system_error(
            errno, std::generic_category(), "ioctl(SIOCGIFINDEX) 失败，接口 " + can_port);
    }
    const int interface_index = ifr.ifr_ifindex;

    if (::ioctl(fd, SIOCGIFFLAGS, &ifr) < 0) {
        throw std::system_error(
            errno, std::generic_category(), "ioctl(SIOCGIFFLAGS) 失败，接口 " + can_port);
    }
    if ((ifr.ifr_flags & IFF_UP) == 0) {
        throw std::system_error(
            ENETDOWN, std::generic_category(), "CAN-FD 接口未开启：" + can_port);
    }

    struct ::sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = interface_index;
    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
        throw std::system_error(
            errno, std::generic_category(), "bind() 绑定接口失败：" + can_port);
    }
}

}  // namespace

SocketCanFdBus::SocketCanFdBus(const std::string & can_port)
    : can_port_(can_port)
{
    if (can_port_.empty() || can_port_.size() >= IFNAMSIZ) {
        throw std::invalid_argument("无效的 CAN-FD 接口名 can_port：" + can_port_);
    }
    fd_ = make_can_fd_socket();
    try {
        bind_can_socket(fd_, can_port_);

        (void)::setsockopt(
            fd_, SOL_SOCKET, SO_RCVBUF,
            &kSocketReceiveBufferBytes, sizeof(kSocketReceiveBufferBytes));
        (void)::setsockopt(
            fd_, SOL_SOCKET, SO_SNDBUF,
            &kSocketSendBufferBytes, sizeof(kSocketSendBufferBytes));

        const int report_rx_queue_drops = 1;
        if (::setsockopt(
            fd_, SOL_SOCKET, SO_RXQ_OVFL,
            &report_rx_queue_drops, sizeof(report_rx_queue_drops)) < 0) {
            throw std::system_error(errno, std::generic_category(), "setsockopt(SO_RXQ_OVFL)");
        }

        const can_err_mask_t error_mask = CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
        if (::setsockopt(
            fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
            &error_mask, sizeof(error_mask)) < 0) {
            throw std::system_error(
                errno, std::generic_category(), "setsockopt(CAN_RAW_ERR_FILTER)");
        }

        const int flags = ::fcntl(fd_, F_GETFL, 0);
        if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
            throw std::system_error(errno, std::generic_category(), "fcntl(O_NONBLOCK)");
        }
    } catch (...) {
        ::close(fd_);
        fd_ = -1;
        throw;
    }
}

SocketCanFdBus::~SocketCanFdBus()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

CanIOResult SocketCanFdBus::send(
    std::uint32_t arbitration_id, const std::uint8_t * data, std::size_t len)
{
    if (fd_ < 0) {
        std::cerr << "SocketCAN-FD 总线尚未打开\n";
        return CanIOResult::ERROR;
    }
    if ((arbitration_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
        std::cerr << "CAN-FD 写入失败，接口 " << can_port_
                  << "：不支持远程帧和错误帧\n";
        return CanIOResult::ERROR;
    }
    if (len > CANFD_MAX_DLEN) {
        std::cerr << "CAN-FD 数据超过 64 字节，接口 " << can_port_ << '\n';
        return CanIOResult::ERROR;
    }

    struct ::canfd_frame frame{};
    frame.can_id = arbitration_id;
    frame.len = static_cast<std::uint8_t>(len);
    // 达妙固件要求 FD + BRS（数据段使用 dbitrate）。
    frame.flags = CANFD_BRS;
    if (len > 0) {
        std::memcpy(frame.data, data, len);
    }

    ssize_t sent = 0;
    do {
        sent = ::write(fd_, &frame, sizeof(frame));
    } while (sent < 0 && errno == EINTR);

    if (sent < 0) {
        const int error = errno;
        if (error == EAGAIN || error == EWOULDBLOCK || error == ENOBUFS) {
            return CanIOResult::TX_BUSY;
        }
        std::cerr << "CAN-FD 写入失败，接口 " << can_port_ << "："
                  << std::error_code(error, std::generic_category()).message() << '\n';
        return CanIOResult::ERROR;
    }
    if (static_cast<std::size_t>(sent) != sizeof(frame)) {
        std::cerr << "CAN-FD 写入长度不足，接口 " << can_port_ << '\n';
        return CanIOResult::ERROR;
    }
    return CanIOResult::OK;
}

CanIOResult SocketCanFdBus::receive(
    std::uint8_t * data, std::size_t & len, std::uint32_t & arbitration_id)
{
    if (fd_ < 0) {
        return CanIOResult::ERROR;
    }

    struct ::canfd_frame frame{};
    struct ::iovec iov{};
    iov.iov_base = &frame;
    iov.iov_len = sizeof(frame);
    alignas(struct ::cmsghdr) char control[CMSG_SPACE(sizeof(std::uint32_t))]{};
    struct ::msghdr message{};
    message.msg_iov = &iov;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);

    ssize_t nbytes = 0;
    do {
        nbytes = ::recvmsg(fd_, &message, 0);
    } while (nbytes < 0 && errno == EINTR);

    if (nbytes < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return CanIOResult::RX_EMPTY;
        }
        std::cerr << "CAN-FD 接收失败，接口 " << can_port_ << "："
                  << std::error_code(errno, std::generic_category()).message() << '\n';
        return CanIOResult::ERROR;
    }

    for (auto * cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
         cmsg = CMSG_NXTHDR(&message, cmsg)) {
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_RXQ_OVFL &&
            cmsg->cmsg_len >= CMSG_LEN(sizeof(std::uint32_t))) {
            std::memcpy(
                &rx_queue_dropped_frames_, CMSG_DATA(cmsg),
                sizeof(rx_queue_dropped_frames_));
        }
    }

    const canid_t raw_can_id = frame.can_id;
    if ((raw_can_id & CAN_ERR_FLAG) != 0U) {
        if ((raw_can_id & CAN_ERR_BUSOFF) != 0U) {
            std::cerr << "SocketCAN-FD 报告 BUS-OFF，接口 " << can_port_ << '\n';
            return CanIOResult::ERROR;
        }
        len = 0;
        arbitration_id = raw_can_id;
        return CanIOResult::RX_SKIPPED;
    }

    if ((message.msg_flags & MSG_DONTROUTE) != 0 ||
        (raw_can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) != 0U) {
        len = 0;
        arbitration_id = raw_can_id;
        return CanIOResult::RX_SKIPPED;
    }

    arbitration_id = raw_can_id & CAN_SFF_MASK;
    if (nbytes == static_cast<ssize_t>(sizeof(struct ::canfd_frame))) {
        len = frame.len;
    } else if (nbytes == static_cast<ssize_t>(sizeof(struct ::can_frame))) {
        const auto * cf = reinterpret_cast<const struct ::can_frame *>(&frame);
        len = cf->can_dlc;
    } else {
        len = 0;
        return CanIOResult::RX_SKIPPED;
    }

    if (len > CANFD_MAX_DLEN) {
        len = 0;
        return CanIOResult::RX_SKIPPED;
    }
    if (len > 0) {
        std::memcpy(data, frame.data, len);
    }
    return CanIOResult::OK;
}

void SocketCanFdBus::set_receive_filters(
    const std::vector<std::uint32_t> & arbitration_ids)
{
    if (fd_ < 0) {
        throw std::runtime_error("SocketCAN-FD 总线尚未打开");
    }
    if (arbitration_ids.empty()) {
        if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0) < 0) {
            throw std::system_error(
                errno, std::generic_category(),
                "setsockopt(CAN_RAW_FILTER) 失败 — 清除过滤器");
        }
        return;
    }

    std::vector<struct ::can_filter> filters;
    filters.reserve(arbitration_ids.size());
    for (const auto id : arbitration_ids) {
        if (id > CAN_SFF_MASK) {
            throw std::invalid_argument("SocketCAN-FD 接收过滤器 ID 超出标准 CAN 范围");
        }
        struct ::can_filter filter{};
        filter.can_id = static_cast<canid_t>(id);
        filter.can_mask = CAN_SFF_MASK;
        filters.push_back(filter);
    }
    if (::setsockopt(
            fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
            filters.size() * sizeof(filters.front())) < 0) {
        throw std::system_error(
            errno, std::generic_category(),
            "setsockopt(CAN_RAW_FILTER) 失败 — 安装反馈过滤器");
    }
}

bool SocketCanFdBus::reopen(const std::string & can_port)
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    try {
        SocketCanFdBus replacement(can_port);
        std::swap(fd_, replacement.fd_);
        can_port_ = can_port;
        rx_queue_dropped_frames_ = 0;
        return true;
    } catch (const std::exception & error) {
        std::cerr << "CAN-FD 重新打开失败：" << error.what() << '\n';
        return false;
    }
}

}  // namespace engibot_hardware
