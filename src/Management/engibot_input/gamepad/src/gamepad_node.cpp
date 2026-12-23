#include "engibot_interfaces/timeouts.hpp"
#include "engibot_input/gamepad_device.hpp"
#include "engibot_input/gamepad_protocol.hpp"
#include "engibot_interfaces/command_constants.hpp"
#include "engibot_interfaces/msg/input_state.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

namespace engibot_input {

namespace {

uint32_t parse_ipv4(const std::string & text, const char * name)
{
    in_addr address{};
    if (text.empty() || inet_pton(AF_INET, text.c_str(), &address) != 1) {
        throw std::invalid_argument(std::string(name) + " 必须是 IPv4 地址");
    }
    const uint32_t host_order = ntohl(address.s_addr);
    if (!is_local_ipv4(host_order)) {
        throw std::invalid_argument(
            std::string(name) + " 必须是回环或本地私有 IPv4 地址");
    }
    return address.s_addr;
}

int open_udp_socket(const std::string & bind_address, int64_t port)
{
    const uint32_t bind_network = parse_ipv4(bind_address, "bind_address");
    if (port <= 0 || port > 65535) {
        throw std::invalid_argument("port 必须在 1..65535 内");
    }
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        throw std::runtime_error("无法创建 UDP socket");
    }
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<uint16_t>(port));
    local.sin_addr.s_addr = bind_network;
    if (::bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0) {
        const std::string reason = std::strerror(errno);
        ::close(fd);
        throw std::runtime_error(
            "无法绑定 UDP " + bind_address + ":" + std::to_string(port) +
            "：" + reason);
    }
    // Bound to one specific local/private IPv4 address; no wildcard default.
    return fd;
}

}  // namespace

class GamepadInputNode final : public rclcpp::Node {
public:
    GamepadInputNode() : Node("gamepad_input")
    {
        const std::string topic = declare_parameter<std::string>(
            "topic", "/input/gamepad/raw");
        const std::string bind_address = declare_parameter<std::string>(
            "bind_address", "127.0.0.1");
        const int64_t port = declare_parameter<int64_t>("port", 9876);
        const std::string peer_address = declare_parameter<std::string>(
            "peer_address", "");
        const int64_t timeout_ms = declare_parameter<int64_t>(
            "timeout_ms", engibot_interfaces::default_timeout_ms());
        if (topic.empty() || timeout_ms <= 0) {
            throw std::invalid_argument("topic 不能为空且 timeout_ms 必须为正");
        }
        if (!peer_address.empty()) {
            peer_specified_ = true;
            peer_network_ = parse_ipv4(peer_address, "peer_address");
        }
        device_.emplace(std::chrono::milliseconds(timeout_ms), std::chrono::steady_clock::now());
        topic_ = topic;
        bind_address_ = bind_address;
        port_ = port;
        peer_address_ = peer_address;
        socket_fd_ = open_udp_socket(bind_address_, port_);
        publisher_ = create_publisher<engibot_interfaces::msg::InputState>(
            topic_, rclcpp::QoS(1).reliable().durability_volatile());
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
            std::lock_guard<std::mutex> lock(device_mutex_);
            publish_state_locked();
        });
        running_.store(true);
        receiver_thread_ = std::thread(&GamepadInputNode::receive_loop, this);
        RCLCPP_INFO(
            get_logger(),
            "手柄 UDP 输入：%s:%lld（peer=%s，timeout=%lld ms），topic=%s",
            bind_address_.c_str(),
            static_cast<long long>(port_),
            peer_specified_ ? peer_address_.c_str() : "任意本地",
            static_cast<long long>(timeout_ms),
            topic_.c_str());
    }

    ~GamepadInputNode() override
    {
        running_.store(false);
        if (receiver_thread_.joinable()) {
            receiver_thread_.join();
        }
        if (socket_fd_ >= 0) {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
    }

private:
    void publish_state_locked()
    {
        const auto raw = device_->snapshot(std::chrono::steady_clock::now());
        const auto & state = raw.packet.state;
        engibot_interfaces::msg::InputState msg;
        msg.header.stamp = now();
        msg.header.frame_id = "gamepad";
        msg.source = engibot_interfaces::command_constants::kSourceGamepad;
        msg.is_online = raw.is_online;
        msg.stream_session = raw.stream_session;
        msg.packet_sequence = ++publish_sequence_;
        msg.disconnect_seq = raw.packet.disable_seq;
        msg.buttons = state.buttons;
        msg.left_trigger = state.left_trigger;
        msg.right_trigger = state.right_trigger;
        msg.left_stick_x = state.left_stick_x;
        msg.left_stick_y = state.left_stick_y;
        msg.right_stick_x = state.right_stick_x;
        msg.right_stick_y = state.right_stick_y;
        publisher_->publish(msg);
    }

    void receive_loop()
    {
        uint8_t buffer[2048];
        while (running_.load() && rclcpp::ok()) {
            pollfd pfd{socket_fd_, POLLIN, 0};
            const int ready = ::poll(&pfd, 1, 20);
            if (ready <= 0) {
                continue;
            }
            if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                continue;
            }
            if ((pfd.revents & POLLIN) == 0) {
                continue;
            }
            sockaddr_in peer{};
            socklen_t peer_length = sizeof(peer);
            const ssize_t received = ::recvfrom(
                socket_fd_, buffer, sizeof(buffer), 0,
                reinterpret_cast<sockaddr *>(&peer), &peer_length);
            if (received <= 0) {
                continue;
            }
            if (peer_specified_ && peer.sin_addr.s_addr != peer_network_) {
                continue;
            }
            const auto received_at = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lock(device_mutex_);
            if (device_->ingest(buffer, static_cast<std::size_t>(received), received_at)) {
                publish_state_locked();
            }
        }
    }

    std::string topic_;
    std::string bind_address_;
    std::string peer_address_;
    int64_t port_{9876};
    bool peer_specified_{false};
    uint32_t peer_network_{0};
    int socket_fd_{-1};
    // Serialize the snapshot through publication with the triggering update.
    std::mutex device_mutex_;
    std::optional<GamepadDevice> device_;
    rclcpp::Publisher<engibot_interfaces::msg::InputState>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::uint64_t publish_sequence_{0};
    std::atomic<bool> running_{false};
    std::thread receiver_thread_;
};

}  // namespace engibot_input

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<engibot_input::GamepadInputNode>();
        rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("gamepad_input"), "启动失败：%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
