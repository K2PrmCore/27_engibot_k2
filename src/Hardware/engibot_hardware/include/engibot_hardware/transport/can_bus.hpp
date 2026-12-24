#ifndef ENGIBOT_HARDWARE__TRANSPORT__CAN_BUS_HPP_
#define ENGIBOT_HARDWARE__TRANSPORT__CAN_BUS_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace engibot_hardware
{

enum class CanIOResult : std::uint8_t
{
    OK,
    RX_EMPTY,    // 接收队列为空，结束本轮读取
    RX_SKIPPED,  // 取到一帧但已跳过，继续读取
    TX_BUSY,     // 发送侧暂忙，当前帧未提交
    ERROR,
};

// CAN / CAN-FD 传输层统一接口。
class CanBus
{
public:
    virtual ~CanBus() = default;

    virtual const std::string & interface_name() const noexcept = 0;

    virtual CanIOResult send(
        std::uint32_t arbitration_id,
        const std::uint8_t * data,
        std::size_t len) = 0;

    /// data 需至少可容纳 CANFD_MAX_DLEN (64) 字节（经典 CAN 仅使用前 8 字节）。
    virtual CanIOResult receive(
        std::uint8_t * data,
        std::size_t & len,
        std::uint32_t & arbitration_id) = 0;

    virtual void set_receive_filters(
        const std::vector<std::uint32_t> & arbitration_ids) = 0;

    virtual std::uint32_t rx_queue_dropped_frames() const noexcept = 0;

    virtual bool reopen(const std::string & interface_name) = 0;
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE__TRANSPORT__CAN_BUS_HPP_
