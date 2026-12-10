#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "serial_driver/codec/et08_decoder.hpp"
#include "serial_driver/native_serial_port.hpp"

namespace engibot_operator_reference
{
class Et08Receiver final : public rclcpp::Node
{
public:
  Et08Receiver() : Node("et08_receiver")
  {
    device_ = declare_parameter<std::string>("device", "");
    if (device_.empty()) {
      throw std::invalid_argument("Provide the ET08 serial device explicitly");
    }
    decoder_.configure(*this, {"/et08_data"});
    serial_thread_ = std::thread([this] { receive(); });
  }

  ~Et08Receiver() override
  {
    running_.store(false);
    serial_thread_.join();
  }

private:
  void receive()
  {
    serial_driver::NativeSerialPort port;
    std::vector<std::uint8_t> bytes(256);
    try {
      // ET08 / SBUS: 100000 baud, no flow control, 8E2.
      port.open(device_, 100000, 0, 2, 2);
      while (running_.load() && rclcpp::ok()) {
        decoder_.feed(bytes.data(), port.receive(bytes));
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "ET08 serial stopped: %s", error.what());
      // Watchdogs revoke authorization. Reopening requires restarting this node.
    }
  }

  std::string device_;
  serial_driver::Et08Decoder decoder_;
  std::atomic<bool> running_{true};
  std::thread serial_thread_;
};
}  // namespace engibot_operator_reference

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<engibot_operator_reference::Et08Receiver>());
  rclcpp::shutdown();
}
