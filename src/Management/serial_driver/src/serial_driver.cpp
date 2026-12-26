#include "serial_driver/serial_driver_node.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <chrono>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace serial_driver
{

namespace
{

uint8_t parseFlowControl(const std::string & value)
{
    if (value == "none") return 0;
    if (value == "hardware") return 1;
    if (value == "software") return 2;
    throw std::invalid_argument("Invalid serial.flow_control: " + value);
}

uint8_t parseParity(const std::string & value)
{
    if (value == "none") return 0;
    if (value == "odd") return 1;
    if (value == "even") return 2;
    throw std::invalid_argument("Invalid serial.parity: " + value);
}

uint8_t parseStopBits(const std::string & value)
{
    if (value == "1" || value == "1.0") return 0;
    if (value == "1.5") return 1;
    if (value == "2" || value == "2.0") return 2;
    throw std::invalid_argument("Invalid serial.stop_bits: " + value);
}

void checkDuplicateTopics(
    const std::vector<std::string> & topics, const std::string & parameter_name)
{
    std::unordered_set<std::string> seen;
    for (const auto & topic : topics) {
        if (!seen.insert(topic).second) {
            throw std::invalid_argument(
                "Duplicate topic '" + topic + "' in parameter '" + parameter_name + "'");
        }
    }
}

}  // namespace

SerialDriverNode::SerialDriverNode(const rclcpp::NodeOptions & options)
    : Node("serial_driver", options)
{
    RCLCPP_INFO(get_logger(), "Starting SerialDriver");

    loadConfig();

    try {
        initializeSerial();
    } catch (const std::exception & ex) {
        RCLCPP_WARN(
            get_logger(), "Initial serial port open failed: %s (will retry in background)",
            ex.what());
    }

    if (rx_config_.enabled()) {
        initializeRxCodec();
    }
    if (tx_config_.enabled()) {
        initializeTxCodec();
    }

    if (rx_codec_) {
        running_.store(true);
        receive_thread_ = std::thread(&SerialDriverNode::receiveLoop, this);
    }

    RCLCPP_INFO(
        get_logger(), "SerialDriver ready: device=%s, rx=%s, tx=%s",
        serial_config_.device.c_str(),
        rx_config_.enabled() ? rx_config_.codec.c_str() : "disabled",
        tx_config_.enabled() ? tx_config_.codec.c_str() : "disabled");
}

SerialDriverNode::~SerialDriverNode()
{
    running_.store(false);
    closePort();
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }
}

void SerialDriverNode::loadConfig()
{
    loadSerialConfig();
    loadRxConfig();
    loadTxConfig();
    validateConfig();
}

void SerialDriverNode::loadSerialConfig()
{
    serial_config_.device = declare_parameter<std::string>("serial.device", "");

    const int64_t baud_rate = declare_parameter<int64_t>("serial.baud_rate", 0);
    if (baud_rate <= 0 || baud_rate > static_cast<int64_t>(std::numeric_limits<uint32_t>::max())) {
        throw std::invalid_argument("serial.baud_rate must be in range 1..UINT32_MAX");
    }
    serial_config_.baud_rate = static_cast<uint32_t>(baud_rate);

    serial_config_.flow_control = declare_parameter<std::string>("serial.flow_control", "none");
    serial_config_.parity = declare_parameter<std::string>("serial.parity", "none");
    serial_config_.stop_bits = declare_parameter<std::string>("serial.stop_bits", "1");
}

void SerialDriverNode::loadRxConfig()
{
    rx_config_.codec = declare_parameter<std::string>("rx.codec", "");
    rx_config_.topics = declareTopicParameter("rx.topic");
}

void SerialDriverNode::loadTxConfig()
{
    tx_config_.codec = declare_parameter<std::string>("tx.codec", "");
    tx_config_.topics = declareTopicParameter("tx.topic");
}

std::vector<std::string> SerialDriverNode::declareTopicParameter(const std::string & name)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;

    const auto & value = declare_parameter(name, rclcpp::ParameterValue{}, descriptor);

    switch (value.get_type()) {
        case rclcpp::ParameterType::PARAMETER_NOT_SET:
            return {};
        case rclcpp::ParameterType::PARAMETER_STRING: {
            const auto topic = value.get<std::string>();
            return topic.empty() ? std::vector<std::string>{} : std::vector<std::string>{topic};
        }
        case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
            return value.get<std::vector<std::string>>();
        default:
            throw std::invalid_argument(
                "Parameter '" + name + "' must be either a string or a string array");
    }
}

void SerialDriverNode::validateConfig() const
{
    if (serial_config_.device.empty()) {
        throw std::invalid_argument("serial.device must not be empty");
    }

    static_cast<void>(parseFlowControl(serial_config_.flow_control));
    static_cast<void>(parseParity(serial_config_.parity));
    static_cast<void>(parseStopBits(serial_config_.stop_bits));

    if (rx_config_.enabled()) {
        if (rx_config_.topics.empty()) {
            throw std::invalid_argument("rx.codec is configured but rx.topic is empty");
        }
        checkDuplicateTopics(rx_config_.topics, "rx.topic");
    } else if (!rx_config_.topics.empty()) {
        throw std::invalid_argument("rx.topic is configured but rx.codec is empty");
    }

    if (tx_config_.enabled()) {
        if (tx_config_.topics.empty()) {
            throw std::invalid_argument("tx.codec is configured but tx.topic is empty");
        }
        checkDuplicateTopics(tx_config_.topics, "tx.topic");
    } else if (!tx_config_.topics.empty()) {
        throw std::invalid_argument("tx.topic is configured but tx.codec is empty");
    }

    if (!rx_config_.enabled() && !tx_config_.enabled()) {
        throw std::invalid_argument("At least one of rx.codec or tx.codec must be configured");
    }
}

void SerialDriverNode::initializeSerial()
{
    std::lock_guard<std::mutex> lock(port_mutex_);
    last_open_attempt_ = std::chrono::steady_clock::now();
    native_port_.open(
        serial_config_.device, serial_config_.baud_rate,
        parseFlowControl(serial_config_.flow_control),
        parseParity(serial_config_.parity),
        parseStopBits(serial_config_.stop_bits));

    RCLCPP_INFO(
        get_logger(), "Opened serial port %s @ %u baud (termios2 backend)",
        serial_config_.device.c_str(), serial_config_.baud_rate);
}

void SerialDriverNode::initializeRxCodec()
{
    rx_codec_ = createRxCodec(rx_config_.codec);
    if (!rx_codec_) {
        throw std::runtime_error("Unknown RX codec: " + rx_config_.codec);
    }
    rx_codec_->configure(*this, rx_config_.topics);
    RCLCPP_INFO(
        get_logger(), "RX codec '%s' configured with %zu topic(s)",
        rx_config_.codec.c_str(), rx_config_.topics.size());
}

void SerialDriverNode::initializeTxCodec()
{
    tx_codec_ = createTxCodec(tx_config_.codec);
    if (!tx_codec_) {
        throw std::runtime_error("Unknown TX codec: " + tx_config_.codec);
    }
    tx_codec_->configure(*this, tx_config_.topics, [this](std::vector<uint8_t> bytes) {
        sendBytes(std::move(bytes));
    });
    RCLCPP_INFO(
        get_logger(), "TX codec '%s' configured with %zu topic(s)",
        tx_config_.codec.c_str(), tx_config_.topics.size());
}

void SerialDriverNode::receiveLoop()
{
    std::vector<uint8_t> buffer(512);

    while (rclcpp::ok() && running_.load()) {
        try {
            ensurePortOpen();
            const size_t bytes_read = portReceive(buffer);
            if (bytes_read == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            rx_codec_->feed(buffer.data(), bytes_read);
        } catch (const std::exception & ex) {
            if (!running_.load()) {
                break;
            }
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000, "Serial RX error: %s", ex.what());
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }
}

void SerialDriverNode::sendBytes(std::vector<uint8_t> bytes)
{
    if (bytes.empty()) {
        return;
    }

    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    try {
        ensurePortOpen();
        portSend(bytes);
    } catch (const std::exception & ex) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 1000, "Serial TX error: %s", ex.what());
    }
}

bool SerialDriverNode::isPortOpen() const
{
    return native_port_.is_open();
}

size_t SerialDriverNode::portReceive(std::vector<uint8_t> & buffer)
{
    return native_port_.receive(buffer);
}

void SerialDriverNode::portSend(const std::vector<uint8_t> & bytes)
{
    native_port_.send(bytes);
}

void SerialDriverNode::ensurePortOpen()
{
    std::lock_guard<std::mutex> lock(port_mutex_);
    if (isPortOpen()) {
        return;
    }

    // 设备不在位时避免 RX/TX 两条路径每周期重复 open：两次重试至少间隔 1s。
    const auto now = std::chrono::steady_clock::now();
    if (last_open_attempt_ != std::chrono::steady_clock::time_point{} &&
        now - last_open_attempt_ < std::chrono::seconds(1)) {
        throw std::runtime_error("serial port not open: " + serial_config_.device);
    }
    last_open_attempt_ = now;

    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Serial port closed, reopening %s",
        serial_config_.device.c_str());
    native_port_.open(
        serial_config_.device, serial_config_.baud_rate,
        parseFlowControl(serial_config_.flow_control),
        parseParity(serial_config_.parity),
        parseStopBits(serial_config_.stop_bits));
    RCLCPP_INFO(get_logger(), "Serial port reopened: %s", serial_config_.device.c_str());
}

void SerialDriverNode::closePort()
{
    std::lock_guard<std::mutex> lock(port_mutex_);
    try {
        native_port_.close();
    } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Failed to close serial port: %s", ex.what());
    }
}

}  // namespace serial_driver

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<serial_driver::SerialDriverNode>(rclcpp::NodeOptions{});
        rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("serial_driver"), "启动失败：%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
