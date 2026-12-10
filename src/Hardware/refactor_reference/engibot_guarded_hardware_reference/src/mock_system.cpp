#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace engibot_guarded_hardware_reference
{
class MockSystem final : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    using hardware_interface::CallbackReturn;
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    const std::array<std::string, 6> fields{"position", "velocity", "effort", "kp", "kd", "enable"};
    for (const auto & joint : info_.joints) {
      if (joint.command_interfaces.size() != fields.size()) return CallbackReturn::ERROR;
      for (std::size_t i = 0; i < fields.size(); ++i) {
        if (joint.command_interfaces[i].name != fields[i]) return CallbackReturn::ERROR;
      }
    }
    joints_.resize(info_.joints.size());
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> states;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      auto & joint = joints_[i];
      const auto & name = info_.joints[i].name;
      states.emplace_back(name, "position", &joint.state[0]);
      states.emplace_back(name, "velocity", &joint.state[1]);
      states.emplace_back(name, "effort", &joint.state[2]);
      states.emplace_back(name, "feedback_age", &joint.state[3]);
      states.emplace_back(name, "error_label", &joint.state[4]);
    }
    return states;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> commands;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      for (std::size_t j = 0; j < joints_[i].command.size(); ++j) {
        commands.emplace_back(info_.joints[i].name, info_.joints[i].command_interfaces[j].name,
          &joints_[i].command[j]);
      }
    }
    return commands;
  }

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    disable();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    disable();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (!(dt > 0.0) || !std::isfinite(dt) || !active_) return hardware_interface::return_type::OK;
    for (auto & joint : joints_) {
      const auto & command = joint.command;
      const bool enabled = command[5] == 1.0 &&
        std::all_of(command.begin(), command.end(), [](double x) { return std::isfinite(x); });
      auto & state = joint.state;
      // Kinematic stand-in: joint-space position servo or velocity direct, no plant dynamics.
      const double spring_rate = command[3] > 0.0 ?
        std::clamp(12.0 * (command[0] - state[0]), -3.0, 3.0) : 0.0;
      state[1] = enabled ? command[1] + spring_rate : 0.0;
      state[0] += state[1] * dt;
      state[2] = enabled ? command[2] : 0.0;
      state[3] = 0.0;
      state[4] = enabled ? 1.0 : 0.0;
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    active_ = get_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    return hardware_interface::return_type::OK;
  }

private:
  struct Joint { std::array<double, 5> state{}; std::array<double, 6> command{}; };
  void disable()
  {
    active_ = false;
    for (auto & joint : joints_) {
      joint.command.fill(0.0);
      joint.state[1] = joint.state[2] = joint.state[4] = 0.0;
    }
  }
  bool active_{};
  std::vector<Joint> joints_;
};
}  // namespace engibot_guarded_hardware_reference

PLUGINLIB_EXPORT_CLASS(engibot_guarded_hardware_reference::MockSystem, hardware_interface::SystemInterface)
