#pragma once

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "serial_driver/codec.hpp"
#include "serial_driver/native_serial_port.hpp"

namespace serial_driver
{

struct SerialConfig
{
    std::string device;
    uint32_t baud_rate = 0;
    std::string flow_control = "none";
    std::string parity = "none";
    std::string stop_bits = "1";
};

struct RxConfig
{
    std::string codec;
    std::vector<std::string> topics;
    bool enabled() const { return !codec.empty(); }
};

struct TxConfig
{
    std::string codec;
    std::vector<std::string> topics;
    bool enabled() const { return !codec.empty(); }
};

class SerialDriverNode : public rclcpp::Node
{
public:
    explicit SerialDriverNode(const rclcpp::NodeOptions & options);
    ~SerialDriverNode() override;

private:
    void loadConfig();
    void loadSerialConfig();
    void loadRxConfig();
    void loadTxConfig();
    void validateConfig() const;
    std::vector<std::string> declareTopicParameter(const std::string & name);

    void initializeSerial();
    void initializeRxCodec();
    void initializeTxCodec();

    void receiveLoop();
    void sendBytes(std::vector<uint8_t> bytes);

    void ensurePortOpen();
    void closePort();
    bool isPortOpen() const;
    size_t portReceive(std::vector<uint8_t> & buffer);
    void portSend(const std::vector<uint8_t> & bytes);

    SerialConfig serial_config_;
    RxConfig rx_config_;
    TxConfig tx_config_;

    NativeSerialPort native_port_;

    std::unique_ptr<RxCodec> rx_codec_;
    std::unique_ptr<TxCodec> tx_codec_;

    std::thread receive_thread_;
    std::atomic<bool> running_{false};
    std::chrono::steady_clock::time_point last_open_attempt_{};

    std::mutex tx_mutex_;
    mutable std::mutex port_mutex_;
};

using SerialDriver = SerialDriverNode;

}  // namespace serial_driver
