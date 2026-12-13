#ifndef ENGIBOT_HARDWARE_CAN_DEVICE_INTERFACE_HPP__
#define ENGIBOT_HARDWARE_CAN_DEVICE_INTERFACE_HPP__

#include "linux/can.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/logger.hpp"

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include <cstdint>
#include <chrono>
#include <string>
#include <memory>
#include <unordered_map>
#include <vector>
#include <iostream>


namespace engibot_hardware{

// HardwareInfo is for <ros2_control> <ros2_control/>
using HardwareInfo = hardware_interface::HardwareInfo;
// is for <joint_x> <joint_x/>
using ComponentInfo = hardware_interface::ComponentInfo;

using CommandInterface = hardware_interface::CommandInterface;
using StateInterface = hardware_interface::StateInterface;

using CallbackReturn = hardware_interface::CallbackReturn;
using return_type = hardware_interface::return_type;

enum class DeviceState : uint8_t {
    ENABLED = 0,
    DISABLED = 1,
    ERROR = 2,
    UNINITIALIZED = 3
};

struct ErrorInfo {
    uint32_t code = 0;
    std::string category;
    std::string message;
    std::chrono::system_clock::time_point timestamp;
    bool recoverable = false;
};

enum class CanReadResult : uint8_t {
    NOT_FOR_ME = 0,
    SUCCESS = 1,
    ERROR = 2
};

enum class CanWriteResult : uint8_t {
    SUCCESS = 0,
    ERROR = 1
};


class CANDeviceInterface {
public:
    CANDeviceInterface() = default;
    virtual ~CANDeviceInterface() = default;
    
    CallbackReturn initialize(
        std::weak_ptr<rclcpp::Node> node,
        const std::string& device_name,
        const hardware_interface::ComponentInfo& info
    ){
        node_ = node;
        device_name_ = device_name;
        
        auto node_ptr = node.lock();
        if (!node_ptr) {
            std::cerr << "Failed to lock node weak_ptr during initialization of device '" 
                      << device_name << "'" << std::endl;
            return CallbackReturn::ERROR;
        }
        
        logger_ = std::make_shared<rclcpp::Logger>(node_ptr->get_logger().get_child(device_name_));
        clock_ = node_ptr->get_clock();

        RCLCPP_INFO(
            *logger_,
            "Initializing CAN device interface for device '%s'.",
            device_name.c_str()
        );

        return on_init(info);
    };
    
    CallbackReturn configure(std::vector<can_frame>& init_frames){
        RCLCPP_INFO(
            *logger_,
            "Configuring CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_configure(init_frames);
    };
    
    CallbackReturn activate(std::vector<can_frame>& enable_frames){
        RCLCPP_INFO(
            *logger_,
            "Activating CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_activate(enable_frames);
    };
    
    CallbackReturn deactivate(std::vector<can_frame>& disable_frames){
        RCLCPP_INFO(
            *logger_,
            "Deactivating CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_deactivate(disable_frames);
    };
    
    CallbackReturn cleanup(std::vector<can_frame>& cleanup_frames){
        RCLCPP_INFO(
            *logger_,
            "Cleaning up CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_cleanup(cleanup_frames);
    };

    CallbackReturn shutdown(std::vector<can_frame>& shutdown_frames){
        if(logger_){
            RCLCPP_INFO(
                *logger_,
                "Shutting down CAN device interface for device '%s'.",
                device_name_.c_str()
            );
        }

        return on_shutdown(shutdown_frames);
    }
    
    
    virtual CanReadResult read(const struct can_frame& frame) = 0;
    virtual CanWriteResult write(std::unordered_map<uint32_t, struct can_frame>& frames) = 0;
    
    virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() { return {}; }
    virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() { return {}; }

    const std::string& get_name() const { return device_name_; }
    std::shared_ptr<rclcpp::Logger> get_logger() const { return logger_; }
    std::weak_ptr<rclcpp::Node> get_node() const { return node_; }
    std::shared_ptr<rclcpp::Clock> get_clock() const { return clock_; }
    
    virtual std::vector<std::uint32_t> get_receive_can_ids() const { return {}; }
    virtual DeviceState get_device_state() const = 0;

    /**
     * @brief 获取当前设备的待发送失能帧。
     *
     * 具体设备按自身协议提供失能帧，由调用方负责发送。
     *
     * @return 使当前设备失能所需的 CAN 帧列表。
     */
    virtual std::vector<can_frame> get_disable_frames() = 0;

protected:
    virtual CallbackReturn on_init(const hardware_interface::ComponentInfo& info) = 0;
    virtual CallbackReturn on_configure(std::vector<can_frame>&) = 0;
    virtual CallbackReturn on_activate(std::vector<can_frame>&) = 0;
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) = 0;
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) = 0;
    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) = 0;

private:
    std::weak_ptr<rclcpp::Node> node_ = {};
    std::string device_name_;
    std::shared_ptr<rclcpp::Logger> logger_ = nullptr;
    std::shared_ptr<rclcpp::Clock> clock_ = nullptr;
};

};  //namespace engibot_hardware

#endif // ENGIBOT_HARDWARE_CAN_DEVICE_INTERFACE_HPP__
