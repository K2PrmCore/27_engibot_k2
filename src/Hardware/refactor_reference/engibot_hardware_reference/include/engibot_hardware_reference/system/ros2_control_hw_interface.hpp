#ifndef ENGIBOT_HARDWARE_REFERENCE_SYSTEM_ROS2_CONTROL_HW_INTERFACE_HPP_
#define ENGIBOT_HARDWARE_REFERENCE_SYSTEM_ROS2_CONTROL_HW_INTERFACE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <linux/can.h>

#include "hardware_interface/system_interface.hpp"

namespace rclcpp
{
class Node;
}

namespace engibot_hardware
{

class CANDeviceInterface;
class SocketCanBus;
enum class CanIOResult : std::uint8_t;

class EngibotCanDeviceHardwareInterface : public hardware_interface::SystemInterface
{
public:
  EngibotCanDeviceHardwareInterface();
  ~EngibotCanDeviceHardwareInterface() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & hardware_info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Device
  {
    std::unique_ptr<CANDeviceInterface> driver_;
    bool received_valid_feedback_{false};
    std::size_t cycles_without_valid_feedback_{0};
  };

  using DeviceStop = hardware_interface::CallbackReturn (CANDeviceInterface::*)(
    std::vector<can_frame> &);

  bool prepare_device_configuration(std::vector<can_frame> & configuration_frames);
  void dispatch_received_frame(const can_frame & frame);
  void update_feedback_diagnostics();

  CanIOResult send_frame(const can_frame & frame, const char * operation);
  bool send_frames(
    const std::vector<can_frame> & frames, const char * operation,
    std::chrono::milliseconds interval = std::chrono::milliseconds{0});
  bool stop_devices(
    DeviceStop stop, const char * operation, int send_times = 1,
    std::chrono::milliseconds interval = std::chrono::milliseconds{0});
  bool force_disable_all_devices();

  std::string can_port_;
  bool read_all_frames_{false};
  int disable_send_times_{5};
  std::chrono::milliseconds disable_send_interval_{10};

  std::shared_ptr<rclcpp::Node> hardware_node_;
  std::vector<Device> devices_;
  std::unique_ptr<SocketCanBus> can_bus_;

  std::unordered_map<std::uint16_t, std::vector<std::size_t>> device_indices_by_receive_can_id_;
  std::vector<can_frame> received_frames_;
  std::unordered_map<std::uint32_t, can_frame> frames_to_send_;
};

}  // namespace engibot_hardware

#endif  // ENGIBOT_HARDWARE_REFERENCE_SYSTEM_ROS2_CONTROL_HW_INTERFACE_HPP_
