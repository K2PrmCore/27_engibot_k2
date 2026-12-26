#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace serial_driver
{

class NativeSerialPort
{
public:
    NativeSerialPort() : fd_(-1) {}
    ~NativeSerialPort();

    bool is_open() const { return fd_ >= 0; }
    void open(
        const std::string & device, uint32_t baud_rate,
        uint8_t flow_control, uint8_t parity, uint8_t stop_bits);
    void close();
    size_t receive(std::vector<uint8_t> & buffer);
    void send(const std::vector<uint8_t> & bytes);

private:
    int fd_{-1};
};

}  // namespace serial_driver
