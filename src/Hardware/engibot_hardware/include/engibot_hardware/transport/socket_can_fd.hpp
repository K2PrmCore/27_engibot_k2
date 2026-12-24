#ifndef ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_FD_HPP_
#define ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_FD_HPP_

#include "engibot_hardware/transport/can_bus.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace engibot_hardware
{

class SocketCanFdBus final : public CanBus
{
public:
    explicit SocketCanFdBus(const std::string & can_port);

    SocketCanFdBus(const SocketCanFdBus &) = delete;
    SocketCanFdBus & operator=(const SocketCanFdBus &) = delete;
    SocketCanFdBus(SocketCanFdBus &&) = delete;
    SocketCanFdBus & operator=(SocketCanFdBus &&) = delete;

    ~SocketCanFdBus() override;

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

#endif  // ENGIBOT_HARDWARE__TRANSPORT__SOCKET_CAN_FD_HPP_
