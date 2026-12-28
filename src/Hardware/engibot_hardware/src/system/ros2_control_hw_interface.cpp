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
#include <array>

#include "engibot_hardware/devices/dji_motor.hpp"
#include "engibot_hardware/devices/dm_motor.hpp"
#include "engibot_hardware/transport/can_bus.hpp"
#include "engibot_hardware/transport/socket_can.hpp"
#include "engibot_hardware/transport/socket_can_fd.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace engibot_hardware
{
namespace
{
constexpr std::size_t kMaxFramesPerRead = 256;
constexpr std::size_t kFeedbackWarningCycles = 1000;

bool read_integer_parameter(
    const std::unordered_map<std::string, std::string> & parameters,
    const char * name, int minimum, int & value, const rclcpp::Logger & logger)
{
    const auto parameter = parameters.find(name);
    if (parameter == parameters.end()) { return true; }

    const auto & text = parameter->second;
    const auto end = text.data() + text.size();
    int parsed = 0;
    const auto result = std::from_chars(text.data(), end, parsed);
    if (result.ec != std::errc{} || result.ptr != end || parsed < minimum) {
        RCLCPP_ERROR(logger, "%s 必须是 >= %d 的整数，实际为 '%s'。", name, minimum, text.c_str());
        return false;
    }

    value = parsed;
    return true;
}

bool parse_bool_parameter(
    const std::unordered_map<std::string, std::string> & parameters,
    const char * name, bool default_value, bool & value, const rclcpp::Logger & logger)
{
    const auto it = parameters.find(name);
    if (it == parameters.end()) {
        value = default_value;
        return true;
    }
    const auto & text = it->second;
    if (text == "true" || text == "True" || text == "TRUE" || text == "1") {
        value = true;
        return true;
    }
    if (text == "false" || text == "False" || text == "FALSE" || text == "0") {
        value = false;
        return true;
    }
    RCLCPP_ERROR(logger, "%s 必须是布尔值，实际为 '%s'。", name, text.c_str());
    return false;
}

}  // namespace

HardwareInterface::HardwareInterface() = default;

HardwareInterface::~HardwareInterface()
{
    if (can_bus_) {
        try {
            force_disable_all_devices();
        } catch (const std::exception & error) {
            RCLCPP_ERROR(hardware_node_->get_logger(), "使设备失能失败：%s", error.what());
        }
    }
}

hardware_interface::CallbackReturn HardwareInterface::on_init(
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
        RCLCPP_ERROR(logger, "硬件 '%s' 需要有效的 can_port 参数。", info_.name.c_str());
        return CallbackReturn::ERROR;
    }
    can_port_ = can_port->second;
    if (!parse_bool_parameter(parameters, "can_fd", true, can_fd_, logger)) {
        return CallbackReturn::ERROR;
    }

    int disable_send_interval_ms = 10;
    if (!read_integer_parameter(parameters, "disable_send_times", 5, disable_send_times_, logger) ||
        !read_integer_parameter(parameters, "disable_send_interval_ms", 10, disable_send_interval_ms, logger))
    { return CallbackReturn::ERROR;  }

    disable_send_interval_ = std::chrono::milliseconds{disable_send_interval_ms};

    try {
        const auto node_name =
            info_.name.empty() ? "engibot_can_hardware" : info_.name + "_communication";
        hardware_node_ = std::make_shared<rclcpp::Node>(node_name);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(logger, "创建硬件节点失败：%s", error.what());
        return CallbackReturn::ERROR;
    }

    devices_.clear();
    devices_.reserve(info_.joints.size());
    for (auto joint : info_.joints) {
        // Preserve joint-specific settings when applying shared defaults.
        joint.parameters.insert(parameters.begin(), parameters.end());

        Device device;
        const auto vendor_it = joint.parameters.find("motor_vendor");
        const std::string vendor = (vendor_it == joint.parameters.end()) ? "DM" : vendor_it->second;
        if (vendor == "DM") {
            device.interface = std::make_unique<DMMotor>();
        } else if (vendor == "DJI") {
            device.interface = std::make_unique<DjiMotor>();
        } else {
            RCLCPP_ERROR(
                hardware_node_->get_logger(),
                "关节 '%s' 的 motor_vendor '%s' 不受支持（仅支持 DM/DJI）。",
                joint.name.c_str(), vendor.c_str());
            return CallbackReturn::ERROR;
        }
        if (device.interface->initialize(hardware_node_, joint.name, joint) != CallbackReturn::SUCCESS) 
        {
            RCLCPP_ERROR(hardware_node_->get_logger(), "初始化关节 '%s' 失败。", joint.name.c_str());
            return CallbackReturn::ERROR;
        }
        devices_.push_back(std::move(device));
    }

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HardwareInterface::on_configure(
    const rclcpp_lifecycle::State &)
{
    std::unique_ptr<CanBus> can_bus;
    try {
        if (can_fd_) {
            can_bus = std::make_unique<SocketCanFdBus>(can_port_);
        } else {
            can_bus = std::make_unique<SocketCanBus>(can_port_);
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(
            hardware_node_->get_logger(), "打开 %s 接口 '%s' 失败：%s",
            can_fd_ ? "CAN-FD" : "经典 CAN", can_port_.c_str(), error.what());
        return CallbackReturn::ERROR;
    }

    std::vector<can_frame> initialization_frames;
    if (!configure_devices(initialization_frames)) {
        return CallbackReturn::ERROR;
    }

    can_bus_ = std::move(can_bus);
    if (!send_frames(initialization_frames, "配置", std::chrono::milliseconds(2))) {
        force_disable_all_devices();
        can_bus_.reset();
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
        hardware_node_->get_logger(), "已打开 %s 接口 '%s'。",
        can_fd_ ? "CAN-FD" : "经典 CAN", can_port_.c_str());
    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HardwareInterface::on_activate(
    const rclcpp_lifecycle::State &)
{
    if (!can_bus_) {
        RCLCPP_ERROR(hardware_node_->get_logger(), "打开 '%s' 之前无法使能。", can_port_.c_str());
        return CallbackReturn::ERROR;
    }

    for (auto & device : devices_) {
        std::vector<can_frame> activation_frames;
        if (device.interface->activate(activation_frames) != CallbackReturn::SUCCESS) {
            RCLCPP_ERROR(hardware_node_->get_logger(), "使能关节 '%s' 失败。", device.interface->get_name().c_str());
            return CallbackReturn::ERROR;
        }
        if (!send_frames(activation_frames, "使能", std::chrono::milliseconds(2))) {
            return CallbackReturn::ERROR;
        }
    }

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    const bool disable_frames_sent = stop_all_devices(
        &CANDeviceInterface::deactivate, "失能", disable_send_times_, disable_send_interval_);
    return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn HardwareInterface::on_cleanup(
    const rclcpp_lifecycle::State &)
{
    const bool disable_frames_sent = stop_all_devices(&CANDeviceInterface::cleanup, "清理");
    can_bus_.reset();
    return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn HardwareInterface::on_shutdown(
    const rclcpp_lifecycle::State &)
{
    const bool disable_frames_sent = stop_all_devices(
        &CANDeviceInterface::shutdown, "关闭", disable_send_times_, disable_send_interval_);
    can_bus_.reset();
    return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn HardwareInterface::on_error(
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
        RCLCPP_ERROR(hardware_node_->get_logger(), "使设备失能失败：%s", error.what());
    }
    can_bus_.reset();

    return disable_frames_sent ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface> HardwareInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    for (auto & device : devices_) {
        auto device_interfaces = device.interface->export_state_interfaces();
        for (auto & interface : device_interfaces) {
            interfaces.emplace_back(std::move(interface));
        }
        interfaces.emplace_back(device.interface->get_name(), "feedback_age", &device.feedback_age_s);
    }
    return interfaces;
}

std::vector<hardware_interface::CommandInterface>
HardwareInterface::export_command_interfaces()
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

hardware_interface::return_type HardwareInterface::read(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    if (!can_bus_) {
        RCLCPP_ERROR(hardware_node_->get_logger(), "read() 中 CAN 接口 '%s' 处于关闭状态。", can_port_.c_str());
        return return_type::ERROR;
    }

    try {
        for (auto & device : devices_) {
            device.received_valid_feedback = false;
        }

        const auto read_start = std::chrono::steady_clock::now();
        std::array<std::uint8_t, CANFD_MAX_DLEN> data{};

        for (std::size_t i = 0; i < kMaxFramesPerRead; ++i) {
            std::size_t len = 0;
            std::uint32_t can_id = 0;
            const auto result = can_bus_->receive(data.data(), len, can_id);

            if (result == CanIOResult::RX_EMPTY) { break; }
            if (result == CanIOResult::RX_SKIPPED) { continue; }
            if (result != CanIOResult::OK) {
                RCLCPP_ERROR(hardware_node_->get_logger(), "读取 CAN 接口 '%s' 失败。", can_port_.c_str());
                return return_type::ERROR;
            }
            if (len > CAN_MAX_DLEN) { continue; }

            can_frame frame{};
            frame.can_id = can_id;
            frame.can_dlc = static_cast<std::uint8_t>(len);
            std::copy_n(data.begin(), len, frame.data);
            dispatch_frame_to_devices(frame);
        }

        //update_feedback_counts
        const auto now = std::chrono::steady_clock::now();

        for (auto & device : devices_) {
            if (device.received_valid_feedback) {
                device.last_feedback = read_start;
                device.missed_feedback_cycles = 0;
            } else if (++device.missed_feedback_cycles > kFeedbackWarningCycles) {
                RCLCPP_WARN(
                    hardware_node_->get_logger(),
                    "关节 '%s' 已连续 %zu 个读取周期没有有效反馈。",
                    device.interface->get_name().c_str(),
                    device.missed_feedback_cycles);
                device.missed_feedback_cycles = 0;
            }

            if (device.last_feedback != std::chrono::steady_clock::time_point{}) {
                device.feedback_age_s =
                    std::chrono::duration<double>(now - device.last_feedback).count();
            }
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(hardware_node_->get_logger(), "CAN 读取失败：%s", error.what());
        return return_type::ERROR;
    }

    return return_type::OK;
}

hardware_interface::return_type HardwareInterface::write(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        return return_type::OK;
    }
    if (!can_bus_) {
        RCLCPP_ERROR(hardware_node_->get_logger(), "write() 中 CAN 接口 '%s' 处于关闭状态。", can_port_.c_str());
        return return_type::ERROR;
    }

    try {
        std::unordered_map<std::uint32_t, can_frame> frames_to_send;
        for (auto & device : devices_) {
            if (device.interface->write(frames_to_send) != CanWriteResult::SUCCESS) {
                RCLCPP_ERROR(hardware_node_->get_logger(), "准备关节 '%s' 的 CAN 命令失败。", device.interface->get_name().c_str());
                return return_type::ERROR;
            }
        }

        for (const auto & entry : frames_to_send) {
            const auto result = send_frame(entry.second, "写入");
            if (result == CanIOResult::TX_BUSY) {
                continue;
            }
            if (result != CanIOResult::OK) {
                return return_type::ERROR;
            }
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(hardware_node_->get_logger(), "CAN 写入失败：%s", error.what());
        return return_type::ERROR;
    }

    return return_type::OK;
}

bool HardwareInterface::configure_devices(std::vector<can_frame> & initialization_frames)
{
    device_indices_by_can_id_.clear();

    for (std::size_t device_index = 0; device_index < devices_.size(); ++device_index) {
        auto & device = devices_[device_index];
        std::vector<can_frame> device_frames;
        if (device.interface->configure(device_frames) != CallbackReturn::SUCCESS) {
            RCLCPP_ERROR(hardware_node_->get_logger(), "配置关节 '%s' 失败。", device.interface->get_name().c_str());
            return false;
        }
        initialization_frames.insert(initialization_frames.end(), device_frames.begin(), device_frames.end());

        for (const auto can_id : device.interface->get_receive_can_ids()) {
            device_indices_by_can_id_[can_id].push_back(device_index);
        }
        device.missed_feedback_cycles = 0;
        device.received_valid_feedback = false;
        device.last_feedback = {};
        device.feedback_age_s = std::numeric_limits<double>::infinity();

    }

    return true;
}

void HardwareInterface::dispatch_frame_to_devices(const can_frame & frame)
{
    const auto match = device_indices_by_can_id_.find(frame.can_id);
    if (match == device_indices_by_can_id_.end()) {
        return;
    }

    for (const auto device_index : match->second) {
        auto & device = devices_[device_index];
        const auto result = device.interface->read(frame);

        if (result == CanReadResult::SUCCESS) {
            device.received_valid_feedback = true;
        } else if (result == CanReadResult::ERROR) {
            RCLCPP_ERROR_THROTTLE(
                hardware_node_->get_logger(), *hardware_node_->get_clock(), 2000,
                "关节 '%s' 处理 CAN 帧 0x%X 失败。",
                device.interface->get_name().c_str(), frame.can_id);
        }
    }
}


CanIOResult HardwareInterface::send_frame(
    const can_frame & frame, const char * operation)
{
    const auto result = can_bus_->send(frame.can_id, frame.data, frame.can_dlc);
    const auto logger = hardware_node_->get_logger();

    if (result == CanIOResult::TX_BUSY) {
        RCLCPP_WARN_THROTTLE(logger, *hardware_node_->get_clock(), 5000, "CAN 接口 '%s' 在 %s 期间繁忙，跳过帧 0x%X。", can_port_.c_str(), operation, frame.can_id);
    } else if (result != CanIOResult::OK) {
        RCLCPP_ERROR(logger, "CAN 接口 '%s' 发送帧 0x%X 失败，阶段：%s。", can_port_.c_str(), frame.can_id, operation);
    }

    return result;
}

bool HardwareInterface::send_frames(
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

bool HardwareInterface::stop_all_devices(
    DeviceStop stop, const char * operation, int send_times, std::chrono::milliseconds interval)
{
    if (!can_bus_) {
        return true;
    }

    bool sent_all = true;
    for (auto & device : devices_) {
        std::vector<can_frame> disable_frames;
        if (std::invoke(stop, *device.interface, disable_frames) != CallbackReturn::SUCCESS) {
            RCLCPP_ERROR(hardware_node_->get_logger(), "执行 %s 操作时关节 '%s' 失败。", operation, device.interface->get_name().c_str());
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

bool HardwareInterface::force_disable_all_devices()
{
    bool sent_all = true;
    for (auto & device : devices_) {
        if (!send_frames(device.interface->get_disable_frames(), "强制失能")) {
            sent_all = false;
        }
    }
    return sent_all;
}

bool parse_bool_parameter(
    const std::unordered_map<std::string, std::string> & parameters,
    const char * name, bool default_value, bool & value, const rclcpp::Logger & logger)
{
    const auto it = parameters.find(name);
    if (it == parameters.end()) {
        value = default_value;
        return true;
    }
    const auto & text = it->second;
    if (text == "true" || text == "True" || text == "TRUE" || text == "1") {
        value = true;
        return true;
    }
    if (text == "false" || text == "False" || text == "FALSE" || text == "0") {
        value = false;
        return true;
    }
    RCLCPP_ERROR(logger, "%s 必须是布尔值，实际为 '%s'。", name, text.c_str());
    return false;
}

}  // namespace engibot_hardware

PLUGINLIB_EXPORT_CLASS(
    engibot_hardware::HardwareInterface,
    hardware_interface::SystemInterface)
