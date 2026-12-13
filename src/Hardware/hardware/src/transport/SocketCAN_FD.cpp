#include "hardware/transport/SocketCAN_FD.hpp"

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

namespace engibot_hardware
{

namespace
{

constexpr int kSocketReceiveBufferBytes = 1024 * 1024;
constexpr int kSocketSendBufferBytes = 256 * 1024;

/// 创建 socket with optional CAN-FD support.
int make_can_socket(bool can_fd)
{
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "socket(PF_CAN, SOCK_RAW, CAN_RAW)");
    }

    // 开启 CAN FD 支持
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

/// 把已经创建好的 CAN socket fd 绑定到 can_port 指定的网卡
void bind_can_socket(int fd, const std::string & can_port)
{
    struct ::ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, can_port.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        throw std::system_error(
            errno, std::generic_category(),
            "ioctl(SIOCGIFINDEX) for interface " + can_port);
    }
    const int interface_index = ifr.ifr_ifindex;

    if (::ioctl(fd, SIOCGIFFLAGS, &ifr) < 0) {
        throw std::system_error(
            errno, std::generic_category(),
            "ioctl(SIOCGIFFLAGS) for interface " + can_port);
    }
    if ((ifr.ifr_flags & IFF_UP) == 0) {
        throw std::system_error(
            ENETDOWN, std::generic_category(), "CAN interface is down: " + can_port);
    }

    struct ::sockaddr_can addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = interface_index;

    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
        throw std::system_error(
            errno, std::generic_category(), "bind() to interface " + can_port);
    }
}

}  // anonymous namespace


SocketCanBus::SocketCanBus(
    const std::string & can_port, bool can_fd, int /*receive_timeout_ms*/)
    : can_port_(can_port), can_fd_(can_fd), fd_(-1)
{
    if (can_port_.empty() || can_port_.size() >= IFNAMSIZ) {
        throw std::invalid_argument("Invalid CAN can_port: " + can_port_);
    }
    fd_ = make_can_socket(can_fd_);
    try {
        bind_can_socket(fd_, can_port_);

        // 给 fd_ 对应的 SocketCAN 套接字设置内核缓冲区
        (void)::setsockopt(
            fd_, SOL_SOCKET, SO_RCVBUF,
            &kSocketReceiveBufferBytes, sizeof(kSocketReceiveBufferBytes));
        (void)::setsockopt(
            fd_, SOL_SOCKET, SO_SNDBUF,
            &kSocketSendBufferBytes, sizeof(kSocketSendBufferBytes));

        // 给 fd_ 对应的 socket 开启接收队列丢帧报告
        const int report_rx_queue_drops = 1;
        if (::setsockopt(
            fd_, SOL_SOCKET, SO_RXQ_OVFL,
            &report_rx_queue_drops, sizeof(report_rx_queue_drops)) < 0)
        {
            throw std::system_error(errno, std::generic_category(), "setsockopt(SO_RXQ_OVFL)");
        }

        // 让当前 socket 接收 Linux 驱动发出的两种 CAN 状态通知
        const can_err_mask_t error_mask = CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
        if (::setsockopt(
            fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
            &error_mask, sizeof(error_mask)) < 0)
        {
            throw std::system_error(errno, std::generic_category(), "setsockopt(CAN_RAW_ERR_FILTER)");
        }

        // 把 fd_ 对应的 CAN socket 设为非阻塞模式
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


CanIOResult SocketCanBus::send(
    std::uint32_t arbitration_id, const std::uint8_t * data, std::size_t len)     //arbitration_id仲裁id，小的先发
{
    if (fd_ < 0) {
        std::cerr << "SocketCAN bus not open " << '\n';
        return CanIOResult::ERROR;
    }

    if ((arbitration_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
        std::cerr << "CAN write failed on " << can_port_
            << ": remote and error frames are not supported\n";
        return CanIOResult::ERROR;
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
            std::cerr << "CAN-FD data exceeds 64 bytes on " << can_port_ << '\n';
            return CanIOResult::ERROR;
        }
        std::memcpy(frame.data, data, len);

        //把一整帧交给 Linux，并检查 write() 的结果。sent 是实际写入的字节数，用有符号类型 ssize_t，因为 write() 失败时会返回 -1
        ssize_t sent;
        do {
            sent = ::write(fd_, &frame, sizeof(frame));
        } while (sent < 0 && errno == EINTR);

        if (sent < 0) {
            const int error = errno;
            if (error == EAGAIN || error == EWOULDBLOCK || error == ENOBUFS) {
                return CanIOResult::TX_BUSY_NO_SEND;
            }

            std::cerr << "CAN write failed on " << can_port_ << ": "
                << std::error_code(error, std::generic_category()).message() << '\n';
            return CanIOResult::ERROR;
        }

        if (static_cast<std::size_t>(sent) != sizeof(frame)) {
            std::cerr << "Short CAN write on " << can_port_ << '\n';
            return CanIOResult::ERROR;
        }
    } else {
        struct ::can_frame frame;
        std::memset(&frame, 0, sizeof(frame));
        frame.can_id = arbitration_id;
        frame.can_dlc = static_cast<std::uint8_t>(len);
        if (len > CAN_MAX_DLEN) {
            std::cerr << "CAN data exceeds 8 bytes on " << can_port_ << '\n';
            return CanIOResult::ERROR;
        }
        std::memcpy(frame.data, data, len);

        ssize_t sent;
        do {
            sent = ::write(fd_, &frame, sizeof(frame));
        } while (sent < 0 && errno == EINTR);
        if (sent < 0) {
            const int error = errno;
            if (error == EAGAIN || error == EWOULDBLOCK || error == ENOBUFS) {
                return CanIOResult::TX_BUSY_NO_SEND;
            }

            std::cerr << "CAN write failed on " << can_port_ << ": "
                << std::error_code(error, std::generic_category()).message() << '\n';
            return CanIOResult::ERROR;
        }
        if (static_cast<std::size_t>(sent) != sizeof(frame)) {
            std::cerr << "Short CAN write on " << can_port_ << '\n';
            return CanIOResult::ERROR;
        }
    }

    return CanIOResult::OK;
}


CanIOResult SocketCanBus::receive(
    std::uint8_t * data, std::size_t & len, std::uint32_t & arbitration_id)
{
    if (fd_ < 0) {
        return CanIOResult::ERROR;
    }

    struct ::canfd_frame frame;
    std::memset(&frame, 0, sizeof(frame));    //清零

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
            return CanIOResult::RX_EMPTY_OVER;    //非阻塞 recvmsg() 返回 EAGAIN 或 EWOULDBLOCK，表示此刻队列里没帧，可以结束本轮读取。
        }
        std::cerr << "CAN receive failed on " << can_port_ << ": "
            << std::error_code(errno, std::generic_category()).message() << '\n';
        return CanIOResult::ERROR;
    }

    for (auto * cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
        cmsg = CMSG_NXTHDR(&message, cmsg))
    {
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_RXQ_OVFL &&
            cmsg->cmsg_len >= CMSG_LEN(sizeof(std::uint32_t)))
        {
            std::memcpy(
                &rx_queue_dropped_frames_, CMSG_DATA(cmsg),
                sizeof(rx_queue_dropped_frames_));
        }
    }



    const canid_t raw_can_id = frame.can_id;
    if ((raw_can_id & CAN_ERR_FLAG) != 0U) {
        if ((raw_can_id & CAN_ERR_BUSOFF) != 0U) {
            std::cerr << "SocketCAN reported BUS-OFF on interface " << can_port_ << '\n';
            return CanIOResult::ERROR;      //收到了 BUS-OFF 通知，CAN 总线已离线
        }
        len = 0;
        arbitration_id = raw_can_id;
        return CanIOResult::RX_SKIPPED_A_FRAME;     //收到了其他总线通知，比如重启通知。继续读后面的电机反馈。
    }

    // 只向电机层交付标准数据帧，忽略本机回显、远程帧和扩展帧。
    if ((message.msg_flags & MSG_DONTROUTE) != 0 ||
        (raw_can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) != 0U) {
        len = 0;
        arbitration_id = raw_can_id;
        return CanIOResult::RX_SKIPPED_A_FRAME;     //收到了本机回环、扩展帧或远程帧。按当前的达妙接收规则跳过它。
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
        return CanIOResult::RX_SKIPPED_A_FRAME;     //recvmsg() 交回的整帧大小既不是经典 CAN 的 16 字节，也不是 FD 的 72 字节。
    }

    if (len > 64) {
        len = 0;
        return CanIOResult::RX_SKIPPED_A_FRAME;     //帧内声明的载荷 len 超过 64，跳过这帧，避免后面的 memcpy() 越界。
    }

    std::memcpy(data, frame.data, len);
    return CanIOResult::OK;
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

bool SocketCanBus::reopen(const std::string & can_port)
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    try {
        SocketCanBus replacement(can_port, can_fd_);
        std::swap(fd_, replacement.fd_);
        can_port_ = can_port;
        rx_queue_dropped_frames_ = 0;
        return true;
    }
    catch (const std::exception & e) {
        std::cerr << "CAN reopen failed: " << e.what() << std::endl;
        return false;
    }
}

}  // namespace engibot_hardware
