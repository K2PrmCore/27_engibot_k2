#ifndef YESENSE_BUFFER_UTILS_HPP_
#define YESENSE_BUFFER_UTILS_HPP_

#include <algorithm>
#include <cstddef>
#include <cstring>

namespace yesense
{

template<typename SerialLike>
std::size_t read_available_bounded(
    SerialLike & serial, unsigned char * buffer, const std::size_t capacity)
{
    const std::size_t available = static_cast<std::size_t>(serial.available());
    const std::size_t requested = std::min(available, capacity);
    if (requested == 0 || buffer == nullptr) {
        return 0;
    }
    return serial.read(buffer, requested);
}

inline bool erase_buffer_range(
    unsigned char * data, const std::size_t capacity, std::size_t & length,
    const std::size_t start, const std::size_t end)
{
    if (data == nullptr || length > capacity || start > end || end >= length) {
        return false;
    }

    const std::size_t removed = end - start + 1;
    const std::size_t tail = length - end - 1;
    std::memmove(data + start, data + end + 1, tail);
    length -= removed;
    std::memset(data + length, 0, removed);
    return true;
}

}  // namespace yesense

#endif  // YESENSE_BUFFER_UTILS_HPP_
