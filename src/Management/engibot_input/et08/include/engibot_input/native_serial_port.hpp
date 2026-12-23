#ifndef ENGIBOT_INPUT__NATIVE_SERIAL_PORT_HPP_
#define ENGIBOT_INPUT__NATIVE_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Minimal native termios2 serial port ported from
// 27_engibot_ref/ros2_ws/src/serial_driver/src/native_serial_port.cpp.
namespace engibot_input {

class NativeSerialPort {
public:
    NativeSerialPort() = default;
    ~NativeSerialPort();

    NativeSerialPort(const NativeSerialPort &) = delete;
    NativeSerialPort & operator=(const NativeSerialPort &) = delete;

    bool is_open() const { return fd_ >= 0; }
    void open(
        const std::string & device,
        uint32_t baud_rate,
        uint8_t flow_control,
        uint8_t parity,
        uint8_t stop_bits);
    void close();
    std::size_t receive(std::vector<uint8_t> & buffer);

private:
    int fd_{-1};
};

}  // namespace engibot_input

#endif  // ENGIBOT_INPUT__NATIVE_SERIAL_PORT_HPP_