#ifndef ENGIBOT_HARDWARE__SOCKETCAN_FD_HPP_
#define ENGIBOT_HARDWARE__SOCKETCAN_FD_HPP_


#include <cstddef>
#include <cstdint>
#include <linux/can.h>
#include <unordered_map>
#include <memory>
#include <string>
#include <vector>


namespace engibot_hardware
{

enum class CanIOResult : std::uint8_t
{
    OK,
    RX_EMPTY_OVER,        // 接收队列为空，结束本轮读取
    RX_SKIPPED_A_FRAME,   // 取到一帧但已跳过，继续读取
    TX_BUSY_NO_SEND,      // 发送侧暂忙，当前帧未提交
    ERROR,
};


class SocketCanBus
{
public:
    explicit SocketCanBus(
        const std::string & can_port,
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
    const std::string & interface_name() const noexcept {return can_port_;}

    /// Return true if CAN-FD is enabled.
    bool can_fd() const noexcept {return can_fd_;}


    CanIOResult send(
        std::uint32_t arbitration_id,
        const std::uint8_t * data,
        std::size_t len);

    /// data must point to a buffer of at least CANFD_MAX_DLEN bytes.
    /// data, len and arbitration_id are valid outputs when the result is CanIOResult::OK.
    CanIOResult receive(
        std::uint8_t * data, 
        std::size_t & len, 
        std::uint32_t & arbitration_id);

    //把接收规则交给 Linux 内核，让内核先按 CAN ID 筛一遍，再把匹配的帧放进这个 socket 的接收队列
    void set_receive_filters(
        const std::vector<std::uint32_t> & arbitration_ids);

    /// Frames dropped from this socket's receive queue since it was opened.
    std::uint32_t rx_queue_dropped_frames() const noexcept
    {
        return rx_queue_dropped_frames_;
    }

    bool reopen(const std::string & interface_name);

private:
    std::string can_port_;
    bool can_fd_;
    int fd_;
    std::uint32_t rx_queue_dropped_frames_{0};
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__SOCKETCAN_FD_HPP_
