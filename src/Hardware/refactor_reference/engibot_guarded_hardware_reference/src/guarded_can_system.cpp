#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "engibot_hardware/devices/dm_motor_interface.hpp"
#include "engibot_hardware/transport/SocketCAN_FD.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace engibot_guarded_hardware_reference
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;
using engibot_hardware::CanIOResult;
using engibot_hardware::CanProcessResult;
using engibot_hardware::DMMotor;
using engibot_hardware::SocketCanBus;

class GuardedCanSystem final : public hardware_interface::SystemInterface
{
public:
  ~GuardedCanSystem() override { disable_all(); }

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    try {
      can_port_ = info_.hardware_parameters.at("can_port");
      feedback_timeout_s_ = parameter("feedback_timeout_ms") / 1000.0;
      const double fd = parameter("can_fd");
      if (can_port_.empty() || feedback_timeout_s_ <= 0.0 || (fd != 0.0 && fd != 1.0)) {
        throw std::invalid_argument("CAN port, mode and positive feedback timeout are required");
      }
      can_fd_ = fd == 1.0;
      node_ = std::make_shared<rclcpp::Node>(info_.name + "_guarded_can");
      joints_.reserve(info_.joints.size());
      frames_.reserve(info_.joints.size());
      std::set<std::uint32_t> sending_ids;
      for (const auto & info_joint : info_.joints) {
        if (info_joint.command_interfaces.size() != 6) {
          throw std::invalid_argument("Expected six ordered URDF command fields for " + info_joint.name);
        }
        auto & joint = joints_.emplace_back();
        joint.motor = std::make_unique<DMMotor>();
        if (joint.motor->initialize(node_, info_joint.name, info_joint) != CallbackReturn::SUCCESS) {
          return CallbackReturn::ERROR;
        }
        std::vector<std::uint16_t> ids;
        if (joint.motor->get_target_receive_headers(ids) != CallbackReturn::SUCCESS ||
            ids.size() != 1 || !receive_index_.emplace(ids.front(), joints_.size() - 1).second) {
          throw std::invalid_argument("Missing or duplicate feedback ID in " + info_.name);
        }
        joint.disable = joint.motor->get_disable_frames().at(0);
        if (!sending_ids.insert(joint.disable.can_id).second) {
          throw std::invalid_argument("Duplicate command ID in " + info_.name);
        }
        joint.motor_commands = joint.motor->export_command_interfaces();
        const std::array<std::string, 6> names{"position", "velocity", "effort", "kp", "kd", "enable"};
        if (joint.motor_commands.size() != names.size()) {
          throw std::runtime_error("Unexpected k2 motor command count");
        }
        for (std::size_t i = 0; i < names.size(); ++i) {
          if (joint.motor_commands[i].get_interface_name() != names[i] ||
              info_joint.command_interfaces[i].name != names[i]) {
            throw std::runtime_error("Unexpected k2 motor command order");
          }
        }
        auto motor_states = joint.motor->export_state_interfaces();
        const auto error = std::find_if(motor_states.begin(), motor_states.end(),
          [](const auto & state) { return state.get_interface_name() == "error_label"; });
        if (error == motor_states.end()) throw std::runtime_error("Missing driver error feedback");
        joint.error = std::make_unique<hardware_interface::StateInterface>(*error);
        frames_.emplace(joint.disable.can_id, joint.disable);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(rclcpp::get_logger("guarded_can"), "%s: %s", info_.name.c_str(), error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      auto socket = std::make_unique<SocketCanBus>(can_port_, can_fd_);
      std::vector<std::uint32_t> filters;
      filters.reserve(receive_index_.size());
      for (const auto & mapping : receive_index_) {
        filters.push_back(mapping.first);
      }
      socket->set_receive_filters(filters);
      bus_ = std::move(socket);
      for (auto & joint : joints_) {
        std::vector<can_frame> frames;
        if (joint.motor->configure(frames) != CallbackReturn::SUCCESS || !send(frames)) {
          stop_and_close(1);
          return CallbackReturn::ERROR;
        }
      }
      reset_commands();
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(), "%s", error.what());
      stop_and_close(1);
      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (!bus_) return CallbackReturn::ERROR;
    reset_commands();
    for (auto & joint : joints_) {
      std::vector<can_frame> frames;
      if (joint.motor->activate(frames) != CallbackReturn::SUCCESS || !send(frames)) {
        disable_all();
        return CallbackReturn::ERROR;
      }
    }
    bus_failed_ = false;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    reset_commands();
    return disable_all() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    return stop_and_close(1);
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return stop_and_close(5);
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    return stop_and_close(1);
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> handles;
    handles.reserve(joints_.size() * 7);
    for (auto & joint : joints_) {
      auto motor_states = joint.motor->export_state_interfaces();
      for (auto & state : motor_states) {
        handles.emplace_back(std::move(state));
      }
      handles.emplace_back(joint.motor->get_name(), "feedback_age", &joint.feedback_age_s);
    }
    return handles;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> handles;
    handles.reserve(joints_.size() * 6);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      for (std::size_t j = 0; j < joints_[i].commands.size(); ++j) {
        handles.emplace_back(info_.joints[i].name, info_.joints[i].command_interfaces[j].name,
          &joints_[i].commands[j]);
      }
    }
    return handles;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!bus_) return return_type::ERROR;
    const auto read_start = Clock::now();
    const auto overflow = bus_->rx_queue_overflow_count();
    std::array<std::uint8_t, CANFD_MAX_DLEN> bytes{};
    bool drained = false;
    try {
      // Keep successful decoding per device, not only the final frame on the bus.
      for (std::size_t i = 0; i < 128; ++i) {
        std::size_t length = 0;
        std::uint32_t id = 0;
        if (!bus_->receive(bytes.data(), length, id)) {
          drained = true;
          break;
        }
        const auto target = receive_index_.find(id);
        if (target == receive_index_.end() || length != CAN_MAX_DLEN) continue;
        can_frame frame{};
        frame.can_id = id;
        frame.can_dlc = CAN_MAX_DLEN;
        std::copy_n(bytes.begin(), CAN_MAX_DLEN, frame.data);
        auto & joint = joints_[target->second];
        if (joint.motor->read(frame) == CanProcessResult::SUCCESS) {
          joint.last_feedback = read_start;
        }
      }
    } catch (const std::exception &) {
      return fail_bus();
    }
    if (!drained || bus_->rx_queue_overflow_count() != overflow) {
      // A saturated queue can contain old responses even when decoding succeeds.
      return fail_bus();
    }
    const auto now = Clock::now();
    for (auto & joint : joints_) {
      joint.feedback_age_s = joint.last_feedback == Clock::time_point{} ?
        std::numeric_limits<double>::infinity() :
        std::chrono::duration<double>(now - joint.last_feedback).count();
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      return return_type::OK;
    }
    if (!bus_ || bus_failed_) return return_type::ERROR;
    const auto now = Clock::now();
    for (auto & joint : joints_) {
      const bool fresh = joint.last_feedback != Clock::time_point{} &&
        std::chrono::duration<double>(now - joint.last_feedback).count() <= feedback_timeout_s_;
      const bool valid = std::all_of(joint.commands.begin(), joint.commands.end(),
        [](double value) { return std::isfinite(value); });
      const double error = joint.error->get_value();
      if (!fresh || !valid || (error != 0.0 && error != 1.0) || joint.commands[5] != 1.0) {
        frames_.at(joint.disable.can_id) = joint.disable;
        continue;
      }
      for (std::size_t i = 0; i < joint.commands.size(); ++i) {
        joint.motor_commands[i].set_value(joint.commands[i]);
      }
      if (joint.motor->write(frames_) != return_type::OK) return fail_bus();
    }
    for (const auto & joint : joints_) {
      if (bus_->send(frames_.at(joint.disable.can_id)) != CanIOResult::OK) return fail_bus();
    }
    return return_type::OK;
  }

private:
  struct Joint
  {
    std::unique_ptr<DMMotor> motor;
    std::vector<hardware_interface::CommandInterface> motor_commands;
    std::unique_ptr<hardware_interface::StateInterface> error;
    can_frame disable{};
    std::array<double, 6> commands{};
    Clock::time_point last_feedback{};
    double feedback_age_s{std::numeric_limits<double>::infinity()};
  };

  double parameter(const std::string & name) const
  {
    const auto & text = info_.hardware_parameters.at(name);
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) throw std::invalid_argument(name);
    return value;
  }

  void reset_commands()
  {
    for (auto & joint : joints_) {
      joint.commands.fill(0.0);
      joint.last_feedback = {};
      joint.feedback_age_s = std::numeric_limits<double>::infinity();
    }
  }

  bool send(const std::vector<can_frame> & frames)
  {
    for (const auto & frame : frames) {
      if (bus_->send(frame) != CanIOResult::OK) return false;
    }
    return true;
  }

  bool disable_all()
  {
    if (!bus_) return true;
    bool succeeded = true;
    for (const auto & joint : joints_) {
      succeeded = (bus_->send(joint.disable) == CanIOResult::OK) && succeeded;
    }
    return succeeded;
  }

  CallbackReturn stop_and_close(int attempts)
  {
    reset_commands();
    bool succeeded = false;
    for (int i = 0; i < attempts; ++i) {
      succeeded = disable_all() || succeeded;
      if (bus_ && i + 1 < attempts) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    bus_.reset();
    return succeeded ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  return_type fail_bus()
  {
    bus_failed_ = true;
    reset_commands();
    disable_all();
    return return_type::ERROR;
  }

  std::string can_port_;
  bool can_fd_{}, bus_failed_{};
  double feedback_timeout_s_{};
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<SocketCanBus> bus_;
  std::vector<Joint> joints_;
  std::unordered_map<std::uint32_t, std::size_t> receive_index_;
  std::unordered_map<std::uint32_t, can_frame> frames_;
};
}  // namespace engibot_guarded_hardware_reference

PLUGINLIB_EXPORT_CLASS(engibot_guarded_hardware_reference::GuardedCanSystem, hardware_interface::SystemInterface)
