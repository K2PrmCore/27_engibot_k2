#include "engibot_hardware/system/ros2_control_hw_interface.hpp"

#include <algorithm>
#include <charconv>
#include <exception>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#include "engibot_hardware/devices/dm_motor_interface.hpp"
#include "engibot_hardware/transport/SocketCAN_FD.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace engibot_hardware
{
namespace
{

constexpr std::size_t kFeedbackWarningCycles = 1000;

bool read_integer_parameter(
  const std::unordered_map<std::string, std::string> & parameters,
  const char * name, int minimum, int & value, const rclcpp::Logger & logger)
{
  const auto parameter = parameters.find(name);
  if (parameter == parameters.end()) {
    return true;
  }

  const auto & text = parameter->second;
  const auto end = text.data() + text.size();
  int parsed = 0;
  const auto result = std::from_chars(text.data(), end, parsed);
  if (result.ec != std::errc{} || result.ptr != end || parsed < minimum) {
    RCLCPP_ERROR(logger, "%s must be an integer >= %d, got '%s'.", name, minimum, text.c_str());
    return false;
  }

  value = parsed;
  return true;
}

bool read_configured_can_ids(
  const hardware_interface::ComponentInfo & joint,
  std::vector<std::uint16_t> & can_ids, const rclcpp::Logger & logger)
{
  const auto parameter = joint.parameters.find("target_receive_headers");
  if (parameter == joint.parameters.end()) {
    return true;
  }

  // The URDF key and uint16_t range are shared with CANDeviceInterface.
  std::istringstream stream(parameter->second);
  for (std::string token; stream >> token;) {
    try {
      std::size_t parsed_chars = 0;
      const auto value = std::stoul(token, &parsed_chars, 0);
      if (token.front() != '-' && parsed_chars == token.size() &&
        value <= std::numeric_limits<std::uint16_t>::max())
      {
        can_ids.push_back(static_cast<std::uint16_t>(value));
        continue;
      }
    } catch (const std::logic_error &) {
      // Report malformed and out-of-range values alike below.
    }

    RCLCPP_ERROR(
      logger, "Joint '%s': invalid CAN ID '%s' in target_receive_headers.",
      joint.name.c_str(), token.c_str());
    return false;
  }

  return true;
}

}  // namespace

EngibotCanDeviceHardwareInterface::EngibotCanDeviceHardwareInterface() = default;

EngibotCanDeviceHardwareInterface::~EngibotCanDeviceHardwareInterface()
{
  if (can_bus_) {
    try {
      force_disable_all_devices();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(hardware_node_->get_logger(), "Failed to disable devices: %s", error.what());
    }
  }
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & hardware_info)
{
  const auto result = hardware_interface::SystemInterface::on_init(hardware_info);
  if (result != CallbackReturn::SUCCESS) {
    return result;
  }

  const auto & parameters = info_.hardware_parameters;
  const auto logger = rclcpp::get_logger("engibot_hardware");
  const auto can_port = parameters.find("can_port");
  if (can_port == parameters.end() || can_port->second.empty() ||
    can_port->second.find_first_of(" \t\r\n") != std::string::npos)
  {
    RCLCPP_ERROR(logger, "Hardware '%s' requires a valid can_port parameter.", info_.name.c_str());
    return CallbackReturn::ERROR;
  }
  can_port_ = can_port->second;

  if (const auto parameter = parameters.find("read_all_frames"); parameter != parameters.end()) {
    const auto & value = parameter->second;
    if (value == "true" || value == "True" || value == "1") {
      read_all_frames_ = true;
    } else if (value == "false" || value == "False" || value == "0") {
      read_all_frames_ = false;
    } else {
      RCLCPP_ERROR(logger, "read_all_frames must be a boolean, got '%s'.", value.c_str());
      return CallbackReturn::ERROR;
    }
  }

  int disable_send_interval_ms = static_cast<int>(disable_send_interval_.count());
  if (!read_integer_parameter(parameters, "disable_send_times", 1, disable_send_times_, logger) ||
    !read_integer_parameter(
      parameters, "disable_send_interval_ms", 0, disable_send_interval_ms, logger))
  {
    return CallbackReturn::ERROR;
  }
  disable_send_interval_ = std::chrono::milliseconds{disable_send_interval_ms};

  try {
    const auto node_name =
      info_.name.empty() ? "engibot_can_hardware" : info_.name + "_communication";
    hardware_node_ = std::make_shared<rclcpp::Node>(node_name);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "Failed to create hardware node: %s", error.what());
    return CallbackReturn::ERROR;
  }

  devices_.clear();
  devices_.reserve(info_.joints.size());
  for (auto joint : info_.joints) {
    // Preserve joint-specific settings when applying shared defaults.
    joint.parameters.insert(parameters.begin(), parameters.end());

    Device device;
    if (!read_configured_can_ids(
        joint, device.configured_receive_can_ids, hardware_node_->get_logger()))
    {
      return CallbackReturn::ERROR;
    }

    device.interface = std::make_unique<DMMotor>();
    if (device.interface->initialize(hardware_node_, joint.name, joint) != CallbackReturn::SUCCESS) {
      RCLCPP_ERROR(
        hardware_node_->get_logger(), "Failed to initialize joint '%s'.", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    devices_.push_back(std::move(device));
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::unique_ptr<SocketCanBus> can_bus;
  try {
    can_bus = std::make_unique<SocketCanBus>(can_port_);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      hardware_node_->get_logger(), "Failed to open CAN port '%s': %s",
      can_port_.c_str(), error.what());
    return CallbackReturn::ERROR;
  }

  std::vector<can_frame> initialization_frames;
  if (!configure_devices(initialization_frames)) {
    return CallbackReturn::ERROR;
  }

  can_bus_ = std::move(can_bus);
  if (!send_frames(initialization_frames, "configure")) {
    force_disable_all_devices();
    can_bus_.reset();
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(hardware_node_->get_logger(), "Opened CAN port '%s'.", can_port_.c_str());
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!can_bus_) {
    RCLCPP_ERROR(
      hardware_node_->get_logger(), "Cannot activate before opening '%s'.", can_port_.c_str());
    return CallbackReturn::ERROR;
  }

  for (auto & device : devices_) {
    std::vector<can_frame> activation_frames;
    if (device.interface->activate(activation_frames) != CallbackReturn::SUCCESS) {
      RCLCPP_ERROR(
        hardware_node_->get_logger(), "Failed to activate joint '%s'.",
        device.interface->get_name().c_str());
      return CallbackReturn::ERROR;
    }
    if (!send_frames(activation_frames, "activate")) {
      return CallbackReturn::ERROR;
    }
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const bool disable_frames_sent = stop_devices(&CANDeviceInterface::deactivate, "deactivate");
  return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const bool disable_frames_sent = stop_devices(&CANDeviceInterface::cleanup, "cleanup");
  can_bus_.reset();
  return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const bool disable_frames_sent = stop_devices(
    &CANDeviceInterface::shutdown, "shutdown", disable_send_times_, disable_send_interval_);
  can_bus_.reset();
  return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn EngibotCanDeviceHardwareInterface::on_error(
  const rclcpp_lifecycle::State &)
{
  if (!can_bus_) {
    return CallbackReturn::SUCCESS;
  }

  bool disable_frames_sent = false;
  try {
    disable_frames_sent = force_disable_all_devices();
    if (!disable_frames_sent && can_bus_->reopen(can_port_)) {
      disable_frames_sent = force_disable_all_devices();
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(hardware_node_->get_logger(), "Failed to disable devices: %s", error.what());
  }
  can_bus_.reset();

  return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface>
EngibotCanDeviceHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (auto & device : devices_) {
    auto device_interfaces = device.interface->export_state_interfaces();
    for (auto & interface : device_interfaces) {
      interfaces.emplace_back(std::move(interface));
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
EngibotCanDeviceHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (auto & device : devices_) {
    auto device_interfaces = device.interface->export_command_interfaces();
    for (auto & interface : device_interfaces) {
      interfaces.emplace_back(std::move(interface));
    }
  }
  return interfaces;
}

hardware_interface::return_type EngibotCanDeviceHardwareInterface::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!can_bus_) {
    RCLCPP_ERROR(
      hardware_node_->get_logger(), "CAN port '%s' is closed in read().", can_port_.c_str());
    return return_type::ERROR;
  }

  try {
    received_frames_.clear();
    const auto result = read_all_frames_ ?
      can_bus_->receiveAllMessages(received_frames_) :
      can_bus_->receiveAllUniqueMessages(received_frames_);
    if (result == CanIOResult::ERROR) {
      RCLCPP_ERROR(hardware_node_->get_logger(), "Failed to read CAN port '%s'.", can_port_.c_str());
      return return_type::ERROR;
    }

    for (auto & device : devices_) {
      device.received_feedback = false;
    }
    for (const auto & frame : received_frames_) {
      dispatch_received_frame(frame);
    }
    update_feedback_counts();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(hardware_node_->get_logger(), "CAN read failed: %s", error.what());
    return return_type::ERROR;
  }

  return return_type::OK;
}

hardware_interface::return_type EngibotCanDeviceHardwareInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // Humble also calls write() while the hardware is inactive.
  if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return return_type::OK;
  }
  if (!can_bus_) {
    RCLCPP_ERROR(
      hardware_node_->get_logger(), "CAN port '%s' is closed in write().", can_port_.c_str());
    return return_type::ERROR;
  }

  try {
    frames_to_send_.clear();
    for (auto & device : devices_) {
      if (device.interface->write(frames_to_send_) != return_type::OK) {
        RCLCPP_ERROR(
          hardware_node_->get_logger(), "Failed to prepare CAN command for joint '%s'.",
          device.interface->get_name().c_str());
        return return_type::ERROR;
      }
    }

    for (const auto & entry : frames_to_send_) {
      const auto result = send_frame(entry.second, "write");
      if (result != CanIOResult::OK && result != CanIOResult::WOULD_BLOCK) {
        return return_type::ERROR;
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(hardware_node_->get_logger(), "CAN write failed: %s", error.what());
    return return_type::ERROR;
  }

  return return_type::OK;
}

bool EngibotCanDeviceHardwareInterface::configure_devices(
  std::vector<can_frame> & initialization_frames)
{
  device_indices_by_can_id_.clear();
  unfiltered_device_indices_.clear();

  for (std::size_t index = 0; index < devices_.size(); ++index) {
    auto & device = devices_[index];
    std::vector<can_frame> device_frames;
    if (device.interface->configure(device_frames) != CallbackReturn::SUCCESS) {
      RCLCPP_ERROR(
        hardware_node_->get_logger(), "Failed to configure joint '%s'.",
        device.interface->get_name().c_str());
      return false;
    }
    initialization_frames.insert(
      initialization_frames.end(), device_frames.begin(), device_frames.end());

    std::vector<std::uint16_t> receive_can_ids;
    if (device.interface->get_target_receive_headers(receive_can_ids) != CallbackReturn::SUCCESS) {
      RCLCPP_ERROR(
        hardware_node_->get_logger(), "Failed to get receive CAN IDs for joint '%s'.",
        device.interface->get_name().c_str());
      return false;
    }

    receive_can_ids.insert(
      receive_can_ids.end(), device.configured_receive_can_ids.begin(),
      device.configured_receive_can_ids.end());
    std::sort(receive_can_ids.begin(), receive_can_ids.end());
    receive_can_ids.erase(
      std::unique(receive_can_ids.begin(), receive_can_ids.end()), receive_can_ids.end());
    if (receive_can_ids.empty()) {
      unfiltered_device_indices_.push_back(index);
    } else {
      for (const auto can_id : receive_can_ids) {
        device_indices_by_can_id_[can_id].push_back(index);
      }
    }

    device.missed_feedback_cycles = 0;
    device.received_feedback = false;
  }

  return true;
}

void EngibotCanDeviceHardwareInterface::dispatch_received_frame(const can_frame & frame)
{
  const auto dispatch = [&](std::size_t index) {
      auto & device = devices_[index];
      const auto result = device.interface->read(frame);
      if (result == CanProcessResult::SUCCESS) {
        device.received_feedback = true;
      } else if (result == CanProcessResult::ERROR) {
        RCLCPP_ERROR(
          hardware_node_->get_logger(), "Joint '%s' failed to process CAN frame 0x%X.",
          device.interface->get_name().c_str(), frame.can_id);
      }
    };

  for (const auto index : unfiltered_device_indices_) {
    dispatch(index);
  }

  const auto can_id = frame.can_id & CAN_EFF_MASK;
  if (can_id > std::numeric_limits<std::uint16_t>::max()) {
    return;
  }
  const auto match = device_indices_by_can_id_.find(static_cast<std::uint16_t>(can_id));
  if (match != device_indices_by_can_id_.end()) {
    for (const auto index : match->second) {
      dispatch(index);
    }
  }
}

void EngibotCanDeviceHardwareInterface::update_feedback_counts()
{
  for (auto & device : devices_) {
    if (device.received_feedback) {
      device.missed_feedback_cycles = 0;
    } else if (++device.missed_feedback_cycles > kFeedbackWarningCycles) {
      RCLCPP_WARN(
        hardware_node_->get_logger(), "Joint '%s' has no valid feedback for %zu read cycles.",
        device.interface->get_name().c_str(), device.missed_feedback_cycles);
      device.missed_feedback_cycles = 0;
    }
  }
}

CanIOResult EngibotCanDeviceHardwareInterface::send_frame(
  const can_frame & frame, const char * operation)
{
  const auto result = can_bus_->send(frame);
  const auto logger = hardware_node_->get_logger();
  if (result == CanIOResult::WOULD_BLOCK) {
    RCLCPP_WARN_THROTTLE(
      logger, *hardware_node_->get_clock(), 5000,
      "CAN port '%s' would block during %s, frame 0x%X skipped.",
      can_port_.c_str(), operation, frame.can_id);
  } else if (result != CanIOResult::OK) {
    RCLCPP_ERROR(
      logger, "CAN port '%s' failed to send frame 0x%X during %s.",
      can_port_.c_str(), frame.can_id, operation);
  }
  return result;
}

bool EngibotCanDeviceHardwareInterface::send_frames(
  const std::vector<can_frame> & frames, const char * operation, std::chrono::milliseconds interval)
{
  bool sent_all = true;
  for (const auto & frame : frames) {
    if (send_frame(frame, operation) != CanIOResult::OK) {
      sent_all = false;
    }
    if (interval.count() > 0) {
      std::this_thread::sleep_for(interval);
    }
  }
  return sent_all;
}

bool EngibotCanDeviceHardwareInterface::stop_devices(
  DeviceStop stop, const char * operation, int send_times, std::chrono::milliseconds interval)
{
  if (!can_bus_) {
    return true;
  }

  bool sent_all = true;
  for (auto & device : devices_) {
    std::vector<can_frame> disable_frames;
    if (std::invoke(stop, *device.interface, disable_frames) != CallbackReturn::SUCCESS) {
      RCLCPP_ERROR(
        hardware_node_->get_logger(), "Failed to %s joint '%s'.",
        operation, device.interface->get_name().c_str());
      sent_all = false;
      disable_frames = device.interface->get_disable_frames();
    }

    bool sent = false;
    for (int attempt = 0; attempt < send_times; ++attempt) {
      if (send_frames(disable_frames, operation, interval)) {
        sent = true;
      }
    }
    sent_all = sent_all && sent;
  }

  return sent_all;
}

bool EngibotCanDeviceHardwareInterface::force_disable_all_devices()
{
  bool sent_all = true;
  for (auto & device : devices_) {
    if (!send_frames(device.interface->get_disable_frames(), "force disable")) {
      sent_all = false;
    }
  }
  return sent_all;
}

}  // namespace engibot_hardware

PLUGINLIB_EXPORT_CLASS(
  engibot_hardware::EngibotCanDeviceHardwareInterface,
  hardware_interface::SystemInterface)
