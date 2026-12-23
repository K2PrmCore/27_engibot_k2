#include "input_interface/timeouts.hpp"
#include "engibot_manager/manager_core.hpp"
#include "input_interface/msg/enable_command.hpp"
#include "input_interface/msg/et08_input.hpp"
#include "input_interface/msg/gamepad_input.hpp"
#include "input_interface/msg/operator_command.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/rclcpp.hpp>

namespace engibot_manager {

namespace {

using GeneratedOperatorCommand = input_interface::msg::OperatorCommand;
static_assert(
    kArmLock == GeneratedOperatorCommand::ARM_LOCK,
    "manager 的 kArmLock 必须与 OperatorCommand.msg 的 ARM_LOCK 一致");
static_assert(
    kArmGravity == GeneratedOperatorCommand::ARM_GRAVITY,
    "manager 的 kArmGravity 必须与 OperatorCommand.msg 的 ARM_GRAVITY 一致");
static_assert(
    kArmTeleop == GeneratedOperatorCommand::ARM_TELEOP,
    "manager 的 kArmTeleop 必须与 OperatorCommand.msg 的 ARM_TELEOP 一致");

}  // namespace

class ManagerNode final : public rclcpp::Node {
public:
    ManagerNode() : Node("engibot_manager"), core_()
    {
        const auto session_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        session_ = session_ns > 0 ? static_cast<uint64_t>(session_ns) : 1ULL;
        session_frame_ = "engibot_manager/" + std::to_string(session_);
        declare_parameter<std::vector<std::string>>(
            "source_priority", std::vector<std::string>{"gamepad", "et08"});
        arm_tracking_mode_ = declare_parameter<std::string>("arm_tracking_mode", "cartesian");
        if (!valid_tracking_mode(arm_tracking_mode_)) {
            throw std::invalid_argument("arm_tracking_mode 只能为 cartesian、hold 或 joint_follow");
        }
        declare_parameter<double>("idle_timeout_s", 0.5);
        const auto timeout_ms = declare_parameter<int64_t>(
            "timeout_ms", input_interface::default_timeout_ms());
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
                throw std::invalid_argument(
                    "idle_timeout_s 必须有限且非负");
            }
        } catch (const std::exception & error) {
            throw std::invalid_argument(
                std::string("管理器参数无效：") + error.what());
        }

        const auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
        et08_subscription_ = create_subscription<input_interface::msg::Et08Input>(
            "/input/et08/raw", command_qos,
            [this](const input_interface::msg::Et08Input & message) {
                et08_callback(message);
            });
        gamepad_subscription_ = create_subscription<input_interface::msg::GamepadInput>(
            "/input/gamepad/raw", command_qos,
            [this](const input_interface::msg::GamepadInput & message) {
                gamepad_callback(message);
            });
        command_publisher_ =
            create_publisher<input_interface::msg::OperatorCommand>(
                "/robot/command", command_qos);
        enable_publisher_ =
            create_publisher<input_interface::msg::EnableCommand>(
                "/robot/enable", command_qos);
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
            publish_command();
        });
        parameter_callback_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> & parameters) {
                return on_set_parameters(parameters);
            });
    }

private:
    void et08_callback(const input_interface::msg::Et08Input & message)
    {
        Et08Raw raw;
        raw.online = message.is_online;
        raw.receiver_session = message.receiver_session;
        raw.disable_seq = message.disable_seq;
        // Et08Input.msg keeps legacy field names: rocker_r/r1 = right X/Y raw
        // counts; rocker_l/l1 = left X/Y raw counts.
        raw.right_stick_x = message.rocker_r;
        raw.right_stick_y = message.rocker_r1;
        raw.left_stick_x = message.rocker_l;
        raw.left_stick_y = message.rocker_l1;
        raw.sa = message.sa;
        raw.sb = message.sb;
        raw.sc = message.sc;
        raw.sd = message.sd;
        core_.receive_et08(raw, std::chrono::steady_clock::now());
    }

    void gamepad_callback(const input_interface::msg::GamepadInput & message)
    {
        GamepadRaw raw;
        raw.online = message.is_online;
        raw.receiver_session = message.receiver_session;
        raw.session = message.session;
        raw.sequence = message.sequence;
        raw.disable_seq = message.disable_seq;
        raw.buttons = message.buttons;
        raw.left_trigger = message.left_trigger;
        raw.right_trigger = message.right_trigger;
        raw.left_stick_x = message.left_stick_x;
        raw.left_stick_y = message.left_stick_y;
        raw.right_stick_x = message.right_stick_x;
        raw.right_stick_y = message.right_stick_y;
        core_.receive_gamepad(raw, std::chrono::steady_clock::now());
    }

    rcl_interfaces::msg::SetParametersResult on_set_parameters(
        const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        std::optional<std::vector<std::string>> new_priority;
        std::optional<std::string> new_tracking_mode;
        std::optional<int64_t> new_timeout_ms;
        std::optional<double> new_idle_timeout;
        for (const auto & parameter : parameters) {
            if (parameter.get_name() == "arm_tracking_mode") {
                if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
                    !valid_tracking_mode(parameter.as_string())) {
                    result.successful = false;
                    result.reason = "arm_tracking_mode 只能为 cartesian、hold 或 joint_follow";
                    return result;
                }
                new_tracking_mode = parameter.as_string();
            } else if (parameter.get_name() == "source_priority") {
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
        if (new_tracking_mode && *new_tracking_mode != arm_tracking_mode_) {
            arm_tracking_mode_ = *new_tracking_mode;
            tracking_switch_pending_ = true;
        }
        return result;
    }

    static bool valid_tracking_mode(const std::string & mode)
    {
        return mode == "cartesian" || mode == "joint_follow" || mode == "hold";
    }

    // 仅替换已授权的机械臂遥操作意图，不改变仲裁、手动权或任何通道代次。
    void select_arm_tracking(OperatorOutput & output)
    {
        if (!output.arm_manual_control || output.arm_epoch == 0 ||
            output.arm_mode != kArmTeleop) {
            return;
        }
        if (tracking_switch_pending_) {
            const bool neutral = output.arm_vx == 0.0 && output.arm_vy == 0.0 &&
                output.arm_vz == 0.0 && output.arm_wx == 0.0 &&
                output.arm_wy == 0.0 && output.arm_wz == 0.0;
            tracking_switch_pending_ = !neutral;
            output.arm_mode = kArmLock;
        } else if (arm_tracking_mode_ == "joint_follow") {
            output.arm_mode = GeneratedOperatorCommand::ARM_JOINT_FOLLOW;
        } else if (arm_tracking_mode_ == "hold") {
            output.arm_mode = kArmLock;
        } else {
            return;
        }
        output.arm_vx = output.arm_vy = output.arm_vz = 0.0;
        output.arm_wx = output.arm_wy = output.arm_wz = 0.0;
    }

    void publish_command()
    {
        auto output = core_.update(
            std::chrono::steady_clock::now(),
            arm_tracking_mode_ == "joint_follow" && !tracking_switch_pending_);
        select_arm_tracking(output);
        input_interface::msg::EnableCommand enable_msg;
        enable_msg.session = session_;
        enable_msg.sequence = output.sequence;
        enable_msg.swerve_epoch = output.swerve_epoch;
        enable_msg.gimbal_epoch = output.gimbal_epoch;
        enable_msg.arm_epoch = output.arm_epoch;
        enable_msg.gantry_epoch = output.gantry_epoch;
        // Publish authorization first so revocation is not blocked behind the
        // motion command path.
        enable_publisher_->publish(enable_msg);

        input_interface::msg::OperatorCommand msg;
        msg.header.stamp = now();
        msg.header.frame_id = session_frame_;
        msg.source = output.source;
        msg.swerve_manual_control = output.swerve_manual_control;
        msg.gimbal_manual_control = output.gimbal_manual_control;
        msg.arm_manual_control = output.arm_manual_control;
        msg.gantry_manual_control = output.gantry_manual_control;
        msg.arm_mode = output.arm_mode;

        msg.chassis_twist.header.stamp = msg.header.stamp;
        msg.chassis_twist.header.frame_id = "dummy_link";
        msg.chassis_twist.twist.linear.x = output.chassis_vx;
        msg.chassis_twist.twist.linear.y = output.chassis_vy;
        msg.chassis_twist.twist.linear.z = 0.0;
        msg.chassis_twist.twist.angular.x = 0.0;
        msg.chassis_twist.twist.angular.y = 0.0;
        msg.chassis_twist.twist.angular.z = output.chassis_wz;

        msg.arm_twist.header.stamp = msg.header.stamp;
        msg.arm_twist.header.frame_id = "base_link";
        msg.arm_twist.twist.linear.x = output.arm_vx;
        msg.arm_twist.twist.linear.y = output.arm_vy;
        msg.arm_twist.twist.linear.z = output.arm_vz;
        msg.arm_twist.twist.angular.x = output.arm_wx;
        msg.arm_twist.twist.angular.y = output.arm_wy;
        msg.arm_twist.twist.angular.z = output.arm_wz;

        msg.gimbal_yaw_rate = output.gimbal_yaw_rate;
        msg.gantry_vx_ratio = output.gantry_vx_ratio;
        msg.gantry_vy_ratio = output.gantry_vy_ratio;
        msg.sequence = output.sequence;
        msg.swerve_epoch = output.swerve_epoch;
        msg.gimbal_epoch = output.gimbal_epoch;
        msg.arm_epoch = output.arm_epoch;
        msg.gantry_epoch = output.gantry_epoch;
        command_publisher_->publish(msg);
    }

    ManagerCore core_;
    std::string arm_tracking_mode_;
    bool tracking_switch_pending_{false};
    uint64_t session_{0};
    std::string session_frame_;
    rclcpp::Subscription<input_interface::msg::Et08Input>::SharedPtr et08_subscription_;
    rclcpp::Subscription<input_interface::msg::GamepadInput>::SharedPtr gamepad_subscription_;
    rclcpp::Publisher<input_interface::msg::OperatorCommand>::SharedPtr command_publisher_;
    rclcpp::Publisher<input_interface::msg::EnableCommand>::SharedPtr enable_publisher_;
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
