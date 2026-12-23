#include "engibot_interfaces/timeouts.hpp"
#include "engibot_input/et08_decoder.hpp"
#include "engibot_input/et08_device.hpp"
#include "engibot_input/native_serial_port.hpp"
#include "engibot_interfaces/command_constants.hpp"
#include "engibot_interfaces/msg/input_state.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace engibot_input {

static_assert(
    kSwitchLow == engibot_interfaces::msg::InputState::SWITCH_LOW &&
    kSwitchHigh == engibot_interfaces::msg::InputState::SWITCH_HIGH &&
    kSwitchCenter == engibot_interfaces::msg::InputState::SWITCH_CENTER,
    "ET08 开关档位编码必须与 InputState.msg 一致");

class Et08InputNode final : public rclcpp::Node {
public:
    Et08InputNode()
        : Node("et08_input"), decoder_(10)
    {
        port_name_ = declare_parameter<std::string>("port", "/dev/et08");
        baud_rate_ = declare_parameter<int64_t>("baud_rate", 100000);
        const int64_t data_bits = declare_parameter<int64_t>("data_bits", 8);
        const std::string parity_name = declare_parameter<std::string>("parity", "even");
        const int64_t stop_bits = declare_parameter<int64_t>("stop_bits", 2);
        const int64_t lost_frame_limit = declare_parameter<int64_t>("lost_frame_limit", 10);
        const int64_t timeout_ms = declare_parameter<int64_t>(
            "timeout_ms", engibot_interfaces::default_timeout_ms());
        const int64_t reconnect_ms = declare_parameter<int64_t>("reconnect_ms", 500);
        const std::string topic = declare_parameter<std::string>("topic", "/input/et08/raw");

        if (port_name_.empty()) {
            throw std::invalid_argument("port 不能为空");
        }
        if (baud_rate_ <= 0 ||
            baud_rate_ > static_cast<int64_t>(std::numeric_limits<uint32_t>::max())) {
            throw std::invalid_argument("baud_rate 必须为正且能放入 uint32");
        }
        if (data_bits != 8) {
            throw std::invalid_argument("ET08 要求 8 位数据位");
        }
        if (parity_name == "none") {
            parity_code_ = 0;
        } else if (parity_name == "odd") {
            parity_code_ = 1;
        } else if (parity_name == "even") {
            parity_code_ = 2;
        } else {
            throw std::invalid_argument("parity 必须是 none、odd 或 even");
        }
        if (stop_bits == 1) {
            stop_bits_code_ = 0;
        } else if (stop_bits == 2) {
            stop_bits_code_ = 2;
        } else {
            throw std::invalid_argument("stop_bits 必须是 1 或 2");
        }
        if (lost_frame_limit <= 0 || lost_frame_limit > std::numeric_limits<int>::max()) {
            throw std::invalid_argument("lost_frame_limit 必须为正");
        }
        if (timeout_ms <= 0) {
            throw std::invalid_argument("timeout_ms 必须为正");
        }
        if (reconnect_ms <= 0) {
            throw std::invalid_argument("reconnect_ms 必须为正");
        }
        if (topic.empty()) {
            throw std::invalid_argument("topic 不能为空");
        }

        decoder_.set_lost_frame_limit(static_cast<int>(lost_frame_limit));
        device_.emplace(
            std::chrono::milliseconds(timeout_ms),
            std::chrono::steady_clock::now());
        reconnect_ms_ = reconnect_ms;
        topic_ = topic;
        publisher_ = create_publisher<engibot_interfaces::msg::InputState>(
            topic_, rclcpp::QoS(1).reliable().durability_volatile());
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
            std::lock_guard<std::mutex> lock(device_mutex_);
            publish_state_locked();
        });
        running_.store(true);
        serial_thread_ = std::thread(&Et08InputNode::serial_loop, this);
        RCLCPP_INFO(
            get_logger(),
            "ET08 输入：%s @ %lld 波特率（8%c%lld），topic=%s",
            port_name_.c_str(),
            static_cast<long long>(baud_rate_),
            parity_name == "even" ? 'E' : (parity_name == "odd" ? 'O' : 'N'),
            static_cast<long long>(stop_bits),
            topic_.c_str());
    }

    ~Et08InputNode() override
    {
        running_.store(false);
        if (serial_thread_.joinable()) {
            serial_thread_.join();
        }
        port_.close();
    }

private:
    void publish_state_locked()
    {
        const auto raw = device_->publish_snapshot(std::chrono::steady_clock::now());
        engibot_interfaces::msg::InputState msg;
        msg.header.stamp = now();
        msg.header.frame_id = "et08";
        msg.source = engibot_interfaces::command_constants::kSourceEt08;
        msg.is_online = raw.sample.is_online;
        msg.stream_session = raw.stream_session;
        msg.packet_sequence = ++publish_sequence_;
        msg.disconnect_seq = raw.disable_seq;
        if (raw.sample.is_online) {
            msg.right_stick_x = raw.sample.right_stick_x;
            msg.right_stick_y = raw.sample.right_stick_y;
            msg.left_stick_x = raw.sample.left_stick_x;
            msg.left_stick_y = raw.sample.left_stick_y;
            msg.sa = raw.sample.sa;
            // SB 与 SC 同编码：1=MIN、2=MAX、3=CENTER；由 Manager 按 SC/SA 表解释。
            msg.sb = raw.sample.sb;
            msg.sc = raw.sample.sc;
            msg.sd = raw.sample.sd;
        }
        publisher_->publish(msg);
    }

    void serial_loop()
    {
        std::vector<uint8_t> buffer(256);
        while (running_.load() && rclcpp::ok()) {
            try {
                if (!port_.is_open()) {
                    port_.open(
                        port_name_,
                        static_cast<uint32_t>(baud_rate_),
                        0,
                        parity_code_,
                        stop_bits_code_);
                    decoder_.reset();
                    {
                        std::lock_guard<std::mutex> lock(device_mutex_);
                        device_->reset();
                    }
                    RCLCPP_INFO(get_logger(), "已打开 ET08 串口 %s", port_name_.c_str());
                }
                const std::size_t bytes = port_.receive(buffer);
                if (bytes == 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                const auto samples = decoder_.feed(buffer.data(), bytes);
                for (const auto & sample : samples) {
                    const auto received_at = std::chrono::steady_clock::now();
                    std::lock_guard<std::mutex> lock(device_mutex_);
                    device_->update(sample, received_at);
                    if (!sample.is_online) {
                        publish_state_locked();
                    }
                }
            } catch (const std::exception & error) {
                port_.close();
                decoder_.reset();
                {
                    std::lock_guard<std::mutex> lock(device_mutex_);
                    device_->reset();
                    publish_state_locked();
                }
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "ET08 串口错误：%s；正在重连", error.what());
                for (int64_t waited = 0;
                     waited < reconnect_ms_ && running_.load() && rclcpp::ok();
                     waited += 20) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
            }
        }
    }

    std::string port_name_;
    int64_t baud_rate_{100000};
    uint8_t parity_code_{2};
    uint8_t stop_bits_code_{2};
    std::string topic_;
    // Serialize the snapshot through publication with the triggering update.
    std::mutex device_mutex_;
    std::optional<Et08Device> device_;
    int64_t reconnect_ms_{500};
    Et08Decoder decoder_;
    NativeSerialPort port_;
    rclcpp::Publisher<engibot_interfaces::msg::InputState>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::uint64_t publish_sequence_{0};
    std::atomic<bool> running_{false};
    std::thread serial_thread_;
};

}  // namespace engibot_input

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<engibot_input::Et08InputNode>();
        rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("et08_input"), "启动失败：%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
