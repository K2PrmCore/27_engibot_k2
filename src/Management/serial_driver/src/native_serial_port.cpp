#include "serial_driver/native_serial_port.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace serial_driver
{

NativeSerialPort::~NativeSerialPort()
{
    close();
}

void NativeSerialPort::open(
    const std::string & device, uint32_t baud_rate,
    uint8_t flow_control, uint8_t parity, uint8_t stop_bits)
{
    close();

    int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "Failed to open " + device);
    }

    struct termios2 tio;
    if (::ioctl(fd, TCGETS2, &tio) != 0) {
        ::close(fd);
        throw std::system_error(errno, std::generic_category(), "Failed to get termios2 for " + device);
    }

    // Set custom or standard baud rate via BOTHER
    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = baud_rate;
    tio.c_ospeed = baud_rate;

    // Flow control (0: none, 1: hardware, 2: software)
    if (flow_control == 1) {
        tio.c_cflag |= CRTSCTS;
    } else {
        tio.c_cflag &= ~CRTSCTS;
    }
    if (flow_control == 2) {
        tio.c_iflag |= (IXON | IXOFF | IXANY);
    } else {
        tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    }

    // Parity (0: none, 1: odd, 2: even)
    if (parity == 2) {
        tio.c_cflag |= PARENB;
        tio.c_cflag &= ~PARODD;
    } else if (parity == 1) {
        tio.c_cflag |= (PARENB | PARODD);
    } else {
        tio.c_cflag &= ~PARENB;
        tio.c_cflag &= ~PARODD;
    }

    // Stop bits (0: 1, 1: 1.5, 2: 2)
    if (stop_bits == 2) {
        tio.c_cflag |= CSTOPB;
    } else {
        tio.c_cflag &= ~CSTOPB;
    }

    // 8 data bits
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;

    // Raw mode
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tio.c_oflag &= ~OPOST;
    tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

    // Read timeout (100ms)
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;

    if (::ioctl(fd, TCSETS2, &tio) != 0) {
        ::close(fd);
        throw std::system_error(errno, std::generic_category(), "Failed to set termios2 for " + device);
    }

    int flags = ::fcntl(fd, F_GETFL, 0);
    ::fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);

    fd_ = fd;
}

void NativeSerialPort::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

size_t NativeSerialPort::receive(std::vector<uint8_t> & buffer)
{
    if (fd_ < 0) {
        throw std::runtime_error("Port not open");
    }
    ssize_t n = ::read(fd_, buffer.data(), buffer.size());
    if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) {
            return 0;
        }
        throw std::system_error(errno, std::generic_category(), "Serial read error");
    }
    return static_cast<size_t>(n);
}

void NativeSerialPort::send(const std::vector<uint8_t> & bytes)
{
    if (fd_ < 0) {
        throw std::runtime_error("Port not open");
    }
    size_t total_written = 0;
    while (total_written < bytes.size()) {
        ssize_t n = ::write(fd_, bytes.data() + total_written, bytes.size() - total_written);
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            throw std::system_error(errno, std::generic_category(), "Serial write error");
        }
        total_written += static_cast<size_t>(n);
    }
}

}  // namespace serial_driver
