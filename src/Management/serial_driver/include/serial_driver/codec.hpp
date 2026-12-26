#pragma once

#include <rclcpp/rclcpp.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace serial_driver
{

class RxCodec
{
public:
    virtual ~RxCodec() = default;
    virtual void configure(rclcpp::Node & node, const std::vector<std::string> & topics) = 0;
    virtual void feed(const uint8_t * data, size_t size) = 0;
};

class TxCodec
{
public:
    using SendCallback = std::function<void(std::vector<uint8_t>)>;

    virtual ~TxCodec() = default;
    virtual void configure(
        rclcpp::Node & node, const std::vector<std::string> & topics, SendCallback send) = 0;
};

std::unique_ptr<RxCodec> createRxCodec(const std::string & name);
std::unique_ptr<TxCodec> createTxCodec(const std::string & name);

}  // namespace serial_driver