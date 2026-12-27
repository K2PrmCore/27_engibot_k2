#include "engibot_interfaces/timeouts.hpp"
#include "engibot_manager/manager_core.hpp"
#include "engibot_interfaces/msg/control_command.hpp"
#include "engibot_interfaces/msg/vision_aim.hpp"
#include "engibot_interfaces/msg/input_state.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace engibot_manager
{

namespace command_constants = engibot_interfaces::command_constants;

using command_constants::kSourceEt08;
using command_constants::kSourceGamepad;

class ManagerNode final : public rclcpp::Node
{
public:
    ManagerNode() : Node("engibot_manager"), core_()
    {
        const auto session_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        session_ = session_ns > 0 ? static_cast<uint64_t>(session_ns) : 1ULL;
        declare_parameter<std::vector<std::string>>(
            "source_priority", std::vector<std::string>{kSourceGamepad, kSourceEt08});
        declare_parameter<double>("idle_timeout_s", 0.5);
        const auto timeout_ms = declare_parameter<int64_t>(
            "timeout_ms", engibot_interfaces::default_timeout_ms());
        if (timeout_ms <= 0) {
            throw std::invalid_argument("timeout_ms 必须为正整数");
        }
        core_.set_source_timeout(std::chrono::milliseconds(timeout_ms));

        try {
            const auto priority = get_parameter("source_priority").as_string_array();
            const double idle_timeout_s = get_parameter("idle_timeout_s").as_double();
            if (!core_.set_priority(priority)) {
                throw std::invalid_argument(
                    "source_priority 只能包含不重复的 gamepad/et08 项");
            }
            if (!core_.set_idle_timeout(idle_timeout_s)) {
                throw std::invalid_argument("idle_timeout_s 必须有限且非负");
            }
        } catch (const std::exception & error) {
            throw std::invalid_argument(
                std::string("管理器参数无效：") + error.what());
        }

        const auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
        et08_subscription_ = create_subscription<engibot_interfaces::msg::InputState>(
            "/input/et08/raw", command_qos,
            [this](const engibot_interfaces::msg::InputState & message) {
                input_callback(message, kSourceEt08);
            });
        gamepad_subscription_ = create_subscription<engibot_interfaces::msg::InputState>(
            "/input/gamepad/raw", command_qos,
            [this](const engibot_interfaces::msg::InputState & message) {
                input_callback(message, kSourceGamepad);
            });
        command_publisher_ = create_publisher<engibot_interfaces::msg::ControlCommand>(
            "/robot/control", command_qos);
        status_publisher_ = create_publisher<std_msgs::msg::String>(
            "/robot/manager_status", command_qos);
        // ET08 发射自瞄档驱动 vision_node：/vision/enable、/vision/fire（Bool，锁存）。
        vision_enable_publisher_ = create_publisher<std_msgs::msg::Bool>(
            "/vision/enable", command_qos);
        vision_fire_publisher_ = create_publisher<std_msgs::msg::Bool>(
            "/vision/fire", command_qos);
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
            publish_command();
        });
        parameter_callback_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> & parameters) {
                return on_set_parameters(parameters);
            });

        // 可选：视觉自瞄叠加输入（默认不接，行为与既有 bringup 完全一致）。
        // vision_aim_topic 非空时订阅 engibot_vision 输出的 VisionAim，在已授权会话内
        // 覆盖 /robot/control 的 shooter 速度指令与火控模式。
        vision_aim_topic_ = declare_parameter<std::string>("vision_aim_topic", "");
        vision_aim_timeout_s_ = declare_parameter<double>("vision_aim_timeout_s", 0.2);
        if (!std::isfinite(vision_aim_timeout_s_) || vision_aim_timeout_s_ <= 0.0) {
            throw std::invalid_argument("vision_aim_timeout_s 必须为有限正数");
        }
        if (!vision_aim_topic_.empty()) {
            vision_subscription_ = create_subscription<engibot_interfaces::msg::VisionAim>(
                vision_aim_topic_, command_qos,
                [this](const engibot_interfaces::msg::VisionAim & message) {
                    std::lock_guard<std::mutex> lock(vision_mutex_);
                    vision_aim_ = message;
                    vision_aim_stamp_ = std::chrono::steady_clock::now();
                    vision_aim_received_ = true;
                });
        }
    }

private:
    void input_callback(
        const engibot_interfaces::msg::InputState & message, const std::string & source)
    {
        InputStateRaw raw;
        raw.source = source;
        raw.is_online = message.is_online;
        raw.stream_session = message.stream_session;
        raw.packet_sequence = message.packet_sequence;
        raw.disconnect_seq = message.disconnect_seq;
        raw.buttons = message.buttons;
        raw.left_trigger = message.left_trigger;
        raw.right_trigger = message.right_trigger;
        raw.left_stick_x = message.left_stick_x;
        raw.left_stick_y = message.left_stick_y;
        raw.right_stick_x = message.right_stick_x;
        raw.right_stick_y = message.right_stick_y;
        raw.sa = message.sa;
        // ET08 的 SB 三档（1/2/3）透传，Manager 在 SC=2 时按映射表选择 Arm 模式；
        // Gamepad 的 SB 由 Manager 按 buttons 上升沿维护虚拟状态，该消息字段保持 0。
        raw.sb = message.sb;
        raw.sc = message.sc;
        raw.sd = message.sd;
        core_.receive_input(raw, std::chrono::steady_clock::now());
    }

    rcl_interfaces::msg::SetParametersResult on_set_parameters(
        const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        std::optional<std::vector<std::string>> new_priority;
        std::optional<int64_t> new_timeout_ms;
        std::optional<double> new_idle_timeout;
        for (const auto & parameter : parameters) {
            if (parameter.get_name() == "source_priority") {
                if (parameter.get_type() !=
                    rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
                    result.successful = false;
                    result.reason = "source_priority 必须是字符串数组";
                    return result;
                }
                const auto candidate = parameter.as_string_array();
                if (!ManagerCore::is_valid_priority(candidate)) {
                    result.successful = false;
                    result.reason = "source_priority 不支持未知或重复的来源";
                    return result;
                }
                new_priority = candidate;
            } else if (parameter.get_name() == "timeout_ms") {
                if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER ||
                    parameter.as_int() <= 0) {
                    result.successful = false;
                    result.reason = "timeout_ms 必须为正整数";
                    return result;
                }
                new_timeout_ms = parameter.as_int();
            } else if (parameter.get_name() == "idle_timeout_s") {
                double value = 0.0;
                if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    value = parameter.as_double();
                } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                    value = static_cast<double>(parameter.as_int());
                } else {
                    result.successful = false;
                    result.reason = "idle_timeout_s 必须为数值";
                    return result;
                }
                if (!std::isfinite(value) || value < 0.0) {
                    result.successful = false;
                    result.reason = "idle_timeout_s 必须有限且非负";
                    return result;
                }
                new_idle_timeout = value;
            }
        }

        if (new_priority && !core_.set_priority(*new_priority)) {
            result.successful = false;
            result.reason = "应用 source_priority 失败";
            return result;
        }
        if (new_timeout_ms) {
            core_.set_source_timeout(std::chrono::milliseconds(*new_timeout_ms));
        }
        if (new_idle_timeout && !core_.set_idle_timeout(*new_idle_timeout)) {
            result.successful = false;
            result.reason = "应用 idle_timeout_s 失败";
            return result;
        }
        return result;
    }

    void publish_command()
    {
        const auto output = core_.update(std::chrono::steady_clock::now());
        const auto status = core_.status(std::chrono::steady_clock::now());
        engibot_interfaces::msg::ControlCommand msg;
        msg.header.stamp = now();
        msg.header.frame_id = "engibot_manager";
        msg.manager_session = session_;
        msg.sequence = output.sequence;
        msg.authorization_generation = output.authorization_generation;
        msg.source = output.source;
        msg.swerve_mode = output.swerve_mode;
        msg.gimbal_mode = output.gimbal_mode;
        msg.arm_mode = output.arm_mode;
        msg.gantry_mode = output.gantry_mode;

        msg.chassis_twist.linear.x = output.chassis_vx;
        msg.chassis_twist.linear.y = output.chassis_vy;
        msg.chassis_twist.linear.z = 0.0;
        msg.chassis_twist.angular.x = 0.0;
        msg.chassis_twist.angular.y = 0.0;
        msg.chassis_twist.angular.z = output.chassis_wz;

        msg.arm_twist.linear.x = output.arm_vx;
        msg.arm_twist.linear.y = output.arm_vy;
        msg.arm_twist.linear.z = output.arm_vz;
        msg.arm_twist.angular.x = output.arm_wx;
        msg.arm_twist.angular.y = output.arm_wy;
        msg.arm_twist.angular.z = output.arm_wz;

        msg.gimbal_yaw_rate = output.gimbal_yaw_rate;
        msg.gantry_vx = output.gantry_vx;
        msg.gantry_vy = output.gantry_vy;
        msg.shooter_mode = output.shooter_mode;
        msg.shooter_fire_mode = output.shooter_fire_mode;
        msg.shooter_pitch_rate = output.shooter_pitch_rate;
        msg.shooter_yaw_rate = output.shooter_yaw_rate;
        // 视觉自瞄叠加：仅当 Manager 已授权（generation > 0）且 /vision/aim 新鲜有效时，
        // 覆盖 shooter 的速度指令与火控模式（对应旧系统 aim_node 接管 /shoot/cmd 与云台目标）。
        if (output.authorization_generation > 0 && !status.shooter_gravity) {
            const auto aim = active_vision_aim(std::chrono::steady_clock::now());
            if (aim.active) {
                msg.shooter_mode = command_constants::kModeVelocity;
                msg.shooter_fire_mode = aim.fire_mode;
                msg.shooter_pitch_rate = aim.pitch_rate;
                msg.shooter_yaw_rate = aim.yaw_rate;
            }
        }
        command_publisher_->publish(msg);

        // ET08 自瞄：SC=3、SA 去抖为 2(DOWN)、SB 去抖为 2(DOWN)、SA 已 1->2 锁存，且已先在
        // SA=2 拨到 SB=3(预热) 稳定（preheated）后再拨到自瞄；直接拨到自瞄不生效。
        const bool et08_auto_aim = status.online && status.armed &&
            status.source == kSourceEt08 &&
            status.scene == kVirtualScGantry &&
            status.et08_mode_sa == kSwitchHigh &&
            status.et08_mode_sb == kSwitchHigh &&
            status.et08_fire_latched &&
            status.et08_preheated;
        std_msgs::msg::Bool vision_enable;
        vision_enable.data = et08_auto_aim;
        vision_enable_publisher_->publish(vision_enable);
        std_msgs::msg::Bool vision_fire;
        vision_fire.data = et08_auto_aim;
        vision_fire_publisher_->publish(vision_fire);

        std_msgs::msg::String status_msg;
        status_msg.data =
            "{\"source\":\"" + status.source +
            "\",\"online\":" + (status.online ? "true" : "false") +
            ",\"armed\":" + (status.armed ? "true" : "false") +
            ",\"scene\":" + std::to_string(status.scene) +
            ",\"sa\":" + std::to_string(status.sa) +
            ",\"sb\":" + std::to_string(status.sb) +
            ",\"shoot_sa\":" + std::to_string(status.et08_mode_sa) +
            ",\"shoot_sb\":" + std::to_string(status.et08_mode_sb) +
            ",\"fire_latched\":" + (status.et08_fire_latched ? "true" : "false") +
            ",\"preheated\":" + (status.et08_preheated ? "true" : "false") +
            ",\"destination\":" + std::to_string(status.destination) +
            ",\"fric_armed\":" + (status.fric_armed ? "true" : "false") +
            ",\"shooter_gravity\":" + (status.shooter_gravity ? "true" : "false") +
            ",\"handover_blocked\":" + (status.handover_blocked ? "true" : "false") +
            ",\"zero_motion\":" + (status.zero_motion ? "true" : "false") +
            ",\"generation\":" + std::to_string(status.generation) +
            ",\"sequence\":" + std::to_string(status.sequence) + "}";
        status_publisher_->publish(status_msg);
    }

    engibot_interfaces::msg::VisionAim active_vision_aim(TimePoint now)
    {
        std::lock_guard<std::mutex> lock(vision_mutex_);
        if (!vision_aim_received_) {
            return engibot_interfaces::msg::VisionAim();
        }
        const double age = std::chrono::duration<double>(now - vision_aim_stamp_).count();
        if (age > vision_aim_timeout_s_) {
            return engibot_interfaces::msg::VisionAim();
        }
        return vision_aim_;
    }

    ManagerCore core_;
    uint64_t session_{0};
    std::string vision_aim_topic_;
    double vision_aim_timeout_s_{0.2};
    rclcpp::Subscription<engibot_interfaces::msg::VisionAim>::SharedPtr vision_subscription_;
    std::mutex vision_mutex_;
    engibot_interfaces::msg::VisionAim vision_aim_{};
    TimePoint vision_aim_stamp_{};
    bool vision_aim_received_{false};
    rclcpp::Subscription<engibot_interfaces::msg::InputState>::SharedPtr et08_subscription_;
    rclcpp::Subscription<engibot_interfaces::msg::InputState>::SharedPtr gamepad_subscription_;
    rclcpp::Publisher<engibot_interfaces::msg::ControlCommand>::SharedPtr command_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr vision_enable_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr vision_fire_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

}  // namespace engibot_manager

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<engibot_manager::ManagerNode>();
        rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("engibot_manager"), "启动失败：%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
