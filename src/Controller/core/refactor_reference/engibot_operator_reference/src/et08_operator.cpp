#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "engibot_operator_reference/msg/operator_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interface/msg/et08_data.hpp"

namespace engibot_operator_reference
{
using Input = robot_interface::msg::Et08Data;
using Command = msg::OperatorCommand;
using Clock = std::chrono::steady_clock;

class Et08Operator final : public rclcpp::Node
{
public:
  Et08Operator() : Node("et08_operator")
  {
    const auto timeout_ms = declare_parameter<int>("timeout_ms", 200);
    deadband_ = declare_parameter<double>("deadband", 0.06);
    const auto limits = declare_parameter<std::vector<double>>("stick_limits", {});
    const auto signs = declare_parameter<std::vector<double>>("stick_signs", {});
    open_switch_ = declare_parameter<int>("effector_open_sb", 0);
    close_switch_ = declare_parameter<int>("effector_close_sb", 0);
    if (timeout_ms <= 0 || !(deadband_ >= 0 && deadband_ < 1) ||
        limits.size() != limits_.size() || signs.size() != signs_.size() ||
        !std::all_of(limits.begin(), limits.end(), [](double x) { return std::isfinite(x) && x > 0; }) ||
        !std::all_of(signs.begin(), signs.end(), [](double x) { return std::abs(x) == 1; }) ||
        !valid_effector_mapping()) {
      throw std::invalid_argument("Invalid ET08 directions, scales or arming parameters");
    }
    std::copy(limits.begin(), limits.end(), limits_.begin());
    std::copy(signs.begin(), signs.end(), signs_.begin());
    timeout_ = std::chrono::milliseconds(timeout_ms);

    commands_ = create_publisher<Command>("/engibot_reference/operator", rclcpp::QoS(1).reliable());
    receiver_ = create_subscription<Input>("/et08_data", rclcpp::SensorDataQoS().keep_last(1),
      [this](const Input & input) { receive(input); });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      if (expired(Clock::now())) {
        reset_arming();
        publish(Command{});
      }
    });
  }

private:
  bool valid_effector_mapping() const
  {
    return (open_switch_ == 0 && close_switch_ == 0) ||
           (open_switch_ >= 1 && open_switch_ <= 3 &&
            close_switch_ >= 1 && close_switch_ <= 3 && open_switch_ != close_switch_);
  }

  void receive(const Input & input)
  {
    const auto now = Clock::now();
    if (expired(now)) {
      reset_arming();
    }
    last_input_ = now;
    Command command;
    if (!valid(input)) {
      reset_arming();
      publish(command);
      return;
    }

    const double right_x = normalize(input.rocker_r);
    const double right_y = normalize(input.rocker_r1);
    const double left_x = normalize(input.rocker_l);
    const double left_y = normalize(input.rocker_l1);

    if (input.sd == 2) {
      epoch_ = 0;
      saw_release_ = true;
      command.released = true;
    } else if (epoch_ == 0 && saw_release_) {
      // A raised SD with non-neutral sticks consumes the attempt.
      saw_release_ = false;
      const bool effector_neutral = open_switch_ == 0 ||
        (input.sb >= 1 && input.sb <= 3 && input.sb != open_switch_ && input.sb != close_switch_);
      if (effector_neutral && right_x == 0.0 && right_y == 0.0 && left_x == 0.0 && left_y == 0.0) {
        epoch_ = static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
      }
    }

    command.arming_epoch = epoch_;
    command.authorized = epoch_ != 0;
    command.drive_selected = command.authorized && input.sa == 2;
    command.arm_selected = command.authorized && input.sa == 1;
    command.chassis_mode = Command::MANUAL;
    command.arm_mode = Command::LOCK;

    if (command.drive_selected) {
      command.chassis_mode = input.sc == 1 ? Command::SPIN :
        (input.sc == 3 ? Command::FOLLOW : Command::MANUAL);
      command.chassis.twist.linear.x = signs_[0] * limits_[0] * right_y;
      command.chassis.twist.linear.y = signs_[1] * limits_[1] * right_x;
      command.gimbal_yaw_rate = signs_[2] * limits_[2] * left_x;
    }
    if (command.arm_selected) {
      if (input.sc == 1) {
        command.arm_mode = Command::TELEOP;
        command.arm.twist.linear.x = signs_[3] * limits_[3] * right_y;
        command.arm.twist.linear.y = signs_[4] * limits_[4] * right_x;
        command.arm.twist.linear.z = signs_[5] * limits_[5] * left_y;
        command.arm.twist.angular.z = signs_[6] * limits_[6] * left_x;
      } else if (input.sc == 2) {
        command.arm_mode = Command::GRAVITY;
      }
      if (open_switch_ != 0 && input.sb >= 1 && input.sb <= 3) {
        command.effector_direction = input.sb == open_switch_ ? -1 :
          (input.sb == close_switch_ ? 1 : 0);
      }
    }
    publish(command);
  }

  bool valid(const Input & input) const
  {
    const auto in_range = [](std::int16_t x) { return std::abs(static_cast<int>(x)) <= 671; };
    return input.is_online && (input.sa == 1 || input.sa == 2) &&
           input.sc >= 1 && input.sc <= 3 && (input.sd == 1 || input.sd == 2) &&
           in_range(input.rocker_r) && in_range(input.rocker_r1) &&
           in_range(input.rocker_l) && in_range(input.rocker_l1);
  }

  double normalize(std::int16_t raw) const
  {
    const double normalized = static_cast<double>(raw) / 671.0;
    return std::copysign(std::max(std::abs(normalized) - deadband_, 0.0) / (1.0 - deadband_),
      normalized);
  }

  bool expired(Clock::time_point now) const
  {
    return last_input_ == Clock::time_point{} || now - last_input_ > timeout_;
  }

  void reset_arming()
  {
    epoch_ = 0;
    saw_release_ = false;
  }

  void publish(Command command)
  {
    command.chassis.header.stamp = now();
    command.arm.header.stamp = command.chassis.header.stamp;
    command.chassis.header.frame_id = "gimbal_yaw_link";
    command.arm.header.frame_id = "base_link";
    commands_->publish(command);
  }

  // Order: chassis x/y, gimbal yaw, arm x/y/z/yaw.
  std::array<double, 7> limits_{}, signs_{};
  double deadband_{};
  int open_switch_{}, close_switch_{};
  bool saw_release_{};
  std::uint64_t epoch_{};
  Clock::time_point last_input_{};
  std::chrono::milliseconds timeout_{};
  rclcpp::Publisher<Command>::SharedPtr commands_;
  rclcpp::Subscription<Input>::SharedPtr receiver_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
}  // namespace engibot_operator_reference

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<engibot_operator_reference::Et08Operator>());
  rclcpp::shutdown();
}
