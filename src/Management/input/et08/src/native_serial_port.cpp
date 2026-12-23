#include "engibot_input/native_serial_port.hpp"

#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <system_error>
#include <sys/ioctl.h>
#include <unistd.h>

namespace engibot_input {

NativeSerialPort::~NativeSerialPort()
{
    close();
}

void NativeSerialPort::open(
    const std::string & device,
    uint32_t baud_rate,
    uint8_t flow_control,
    uint8_t parity,
    uint8_t stop_bits)
{
    close();

    const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "无法打开 " + device);
    }

    struct termios2 tio;
    if (::ioctl(fd, TCGETS2, &tio) != 0) {
        const int error = errno;
        ::close(fd);
        throw std::system_error(error, std::generic_category(), "获取 termios2 失败，设备 " + device);
    }

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = baud_rate;
    tio.c_ospeed = baud_rate;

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

    if (parity == 2) {
        tio.c_cflag |= PARENB;
        tio.c_cflag &= ~PARODD;
    } else if (parity == 1) {
        tio.c_cflag |= (PARENB | PARODD);
    } else {
        tio.c_cflag &= ~PARENB;
        tio.c_cflag &= ~PARODD;
    }

    if (stop_bits == 2) {
        tio.c_cflag |= CSTOPB;
    } else {
        tio.c_cflag &= ~CSTOPB;
    }

    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tio.c_oflag &= ~OPOST;
    tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

    // 100 ms read timeout; ET08 decoder is fed continuously by the node thread.
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;

    if (::ioctl(fd, TCSETS2, &tio) != 0) {
        const int error = errno;
        ::close(fd);
        throw std::system_error(error, std::generic_category(), "设置 termios2 失败，设备 " + device);
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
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

std::size_t NativeSerialPort::receive(std::vector<uint8_t> & buffer)
{
    if (fd_ < 0) {
        throw std::runtime_error("串口尚未打开");
    }
    const ssize_t n = ::read(fd_, buffer.data(), buffer.size());
    if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) {
            return 0;
        }
        throw std::system_error(errno, std::generic_category(), "串口读取错误");
    }
    return static_cast<std::size_t>(n);
}

}  // namespace engibot_input