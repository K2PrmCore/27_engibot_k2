#include "engibot_input/keyboard_device.hpp"
#include "engibot_input/keyboard_mapper.hpp"
#include "engibot_interfaces/msg/keyboard_input.hpp"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

namespace engibot_input {

namespace {

class Terminal {
public:
    Terminal()
    {
        if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &original_) != 0) {
            throw std::runtime_error("keyboard_input 需要交互式终端");
        }
        auto raw = original_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
            throw std::runtime_error("无法配置终端");
        }
        active_ = true;
    }

    ~Terminal()
    {
        if (active_) {
            tcsetattr(STDIN_FILENO, TCSANOW, &original_);
        }
    }

    Terminal(const Terminal &) = delete;
    Terminal & operator=(const Terminal &) = delete;

private:
    termios original_{};
    bool active_{false};
};

}  // namespace

class KeyboardInputNode final : public rclcpp::Node {
public:
    KeyboardInputNode() : Node("keyboard_input")
    {
        const std::string topic = declare_parameter<std::string>(
            "topic", "/input/keyboard/raw");
        const int chassis_amplitude = declare_parameter<int>("chassis_stick_amplitude", 160);
        const int gimbal_amplitude = declare_parameter<int>("gimbal_stick_amplitude", 280);
        const int arm_amplitude = declare_parameter<int>("arm_stick_amplitude", 160);
        const int key_timeout_ms = declare_parameter<int>("key_timeout_ms", 100);
        if (topic.empty() || chassis_amplitude < 1 || chassis_amplitude > 671 ||
            gimbal_amplitude < 1 || gimbal_amplitude > 671 ||
            arm_amplitude < 1 || arm_amplitude > 671 ||
            key_timeout_ms < 50 || key_timeout_ms > 1000) {
            throw std::invalid_argument(
                "topic、摇杆幅值或 key_timeout_ms 无效");
        }
        KeyboardMapperConfig config;
        config.chassis_amplitude = static_cast<int16_t>(chassis_amplitude);
        config.gimbal_amplitude = static_cast<int16_t>(gimbal_amplitude);
        config.arm_amplitude = static_cast<int16_t>(arm_amplitude);
        config.key_timeout_ms = key_timeout_ms;
        device_.emplace(config);
        publisher_ = create_publisher<engibot_interfaces::msg::KeyboardInput>(
            topic, rclcpp::QoS(1).reliable().durability_volatile());
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
            publish_state();
        });
        print_help(topic);
    }

    bool handle_key(char key)
    {
        if (!device_->handle_key(key, std::chrono::steady_clock::now())) {
            return false;
        }
        publish_state();
        return true;
    }

    void publish_offline()
    {
        device_->disconnect();
        publish_state();
    }

private:
    void print_help(const std::string & topic) const
    {
        std::cout
            << "Keyboard raw output: " << topic << "\n"
            << "e: enable, x: disable/release/clear motion, q: quit/restore terminal\n"
            << "0 none, 1 chassis MANUAL\n"
            << "4 arm TELEOP, 5 arm GRAVITY, 6 arm LOCK\n"
            << "w/s: chassis x or arm x; a/d: chassis y or arm y\n"
            << "j/l: gimbal yaw or arm yaw; i/k: arm z\n"
            << "Motion keys expire after key_timeout_ms; release returns zero.\n"
            << std::flush;
    }

    void publish_state()
    {
        const auto raw = device_->snapshot(std::chrono::steady_clock::now());
        const auto & state = raw.state;
        engibot_interfaces::msg::KeyboardInput msg;
        msg.header.stamp = now();
        msg.header.frame_id = "keyboard";
        msg.is_online = raw.is_online;
        msg.enabled = state.enabled;
        msg.sa = state.sa;
        msg.sc = state.sc;
        // Legacy KeyboardInput.msg names keep the internal stick axis mapping.
        msg.rocker_r = state.right_stick_x;
        msg.rocker_r1 = state.right_stick_y;
        msg.rocker_l = state.left_stick_x;
        msg.rocker_l1 = state.left_stick_y;
        msg.operation_seq = state.operation_seq;
        msg.disable_seq = state.disable_seq;
        msg.enable_seq = state.enable_seq;
        publisher_->publish(msg);
    }

    std::optional<KeyboardDevice> device_;
    rclcpp::Publisher<engibot_interfaces::msg::KeyboardInput>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace engibot_input

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        engibot_input::Terminal terminal;

        auto node = std::make_shared<engibot_input::KeyboardInputNode>();
        bool running = true;
        while (rclcpp::ok() && running) {
            pollfd pfd{STDIN_FILENO, POLLIN, 0};
            const int result = poll(&pfd, 1, 10);
            if (result < 0) {
                if (!rclcpp::ok()) {
                    break;
                }
            } else if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
                break;
            } else if (pfd.revents & POLLIN) {
                char key = 0;
                const ssize_t count = read(STDIN_FILENO, &key, 1);
                if (count == 1) {
                    running = node->handle_key(key);
                }
            }
            rclcpp::spin_some(node);
        }
        if (rclcpp::ok()) {
            node->publish_offline();
        }
    } catch (const std::exception & error) {
        std::cerr << "keyboard_input：" << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}