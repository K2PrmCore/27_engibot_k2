#ifndef ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_HPP_
#define ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_HPP_

#include "engibot_hardware/transport/can_bus.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace engibot_hardware
{

// 经典 CAN 2.0 SocketCAN 传输层（用于大疆等标准 8 字节 CAN 接口，不启用 CAN_RAW_FD_FRAMES）。
class SocketCanBus final : public CanBus
{
public:
    explicit SocketCanBus(const std::string & can_port);

    SocketCanBus(const SocketCanBus &) = delete;
    SocketCanBus & operator=(const SocketCanBus &) = delete;
    SocketCanBus(SocketCanBus &&) = delete;
    SocketCanBus & operator=(SocketCanBus &&) = delete;

    ~SocketCanBus() override;

    const std::string & interface_name() const noexcept override { return can_port_; }

    CanIOResult send(
        std::uint32_t arbitration_id,
        const std::uint8_t * data,
        std::size_t len) override;

    CanIOResult receive(
        std::uint8_t * data,
        std::size_t & len,
        std::uint32_t & arbitration_id) override;

    void set_receive_filters(
        const std::vector<std::uint32_t> & arbitration_ids) override;

    std::uint32_t rx_queue_dropped_frames() const noexcept override
    {
        return rx_queue_dropped_frames_;
    }

    bool reopen(const std::string & interface_name) override;

private:
    std::string can_port_;
    int fd_{-1};
    std::uint32_t rx_queue_dropped_frames_{0};
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_HPP_
