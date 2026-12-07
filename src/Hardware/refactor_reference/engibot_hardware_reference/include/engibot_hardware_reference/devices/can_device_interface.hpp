#ifndef ENGIBOT_HARDWARE_REFERENCE_DEVICES_CAN_DEVICE_INTERFACE_HPP_
#define ENGIBOT_HARDWARE_REFERENCE_DEVICES_CAN_DEVICE_INTERFACE_HPP_

#include "linux/can.h"

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include <cstdint>
#include <chrono>
#include <string>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>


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

enum class CanProcessResult : uint8_t {
    NOT_FOR_ME = 0,
    SUCCESS = 1,
    ERROR = 2
};


class CANDeviceInterface {
public:
    CANDeviceInterface() = default;
    virtual ~CANDeviceInterface() = default;

    CallbackReturn initialize(
        rclcpp::Logger parent_logger,
        rclcpp::Clock::SharedPtr clock,
        const hardware_interface::ComponentInfo& info
    ){
        if (!clock) {
            RCLCPP_ERROR(parent_logger, "No clock provided for CAN device '%s'.", info.name.c_str());
            return CallbackReturn::ERROR;
        }

        device_name_ = info.name;
        logger_ = std::make_shared<rclcpp::Logger>(parent_logger.get_child(device_name_));
        clock_ = std::move(clock);

        RCLCPP_INFO(
            *logger_,
            "Initializing CAN device interface for device '%s'.",
            device_name_.c_str()
        );

        return on_init(info);
    };
    
    CallbackReturn configure(std::vector<can_frame>& configuration_frames){
        RCLCPP_INFO(
            *logger_,
            "Configuring CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_configure(configuration_frames);
    };
    
    CallbackReturn activate(std::vector<can_frame>& activation_frames){
        RCLCPP_INFO(
            *logger_,
            "Activating CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_activate(activation_frames);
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
    
    virtual CanProcessResult read(const struct can_frame& frame) = 0;
    
    virtual hardware_interface::return_type write(
        std::unordered_map<uint32_t, struct can_frame>& frames
    ) = 0;
    
    virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() {
        return {};
    }

    virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() {
        return {};
    }

    virtual CallbackReturn get_receive_can_ids(std::vector<std::uint16_t>& receive_can_ids) {
        receive_can_ids.clear();
        return CallbackReturn::SUCCESS;
    }
    
    
    const std::string& get_name() const { 
        return device_name_; 
    }
    
    std::shared_ptr<rclcpp::Logger> get_logger() const { 
        return logger_; 
    }
    
    rclcpp::Clock::SharedPtr get_clock() const {
        return clock_; 
    }

    virtual DeviceState get_device_state() const = 0;

    virtual std::vector<can_frame> get_disable_frames() = 0;

protected:
    virtual CallbackReturn on_init(
        const hardware_interface::ComponentInfo& info
    ) = 0;
    
    virtual CallbackReturn on_configure(std::vector<can_frame>& configuration_frames) = 0;
    
    virtual CallbackReturn on_activate(std::vector<can_frame>& activation_frames) = 0;
    
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) = 0;
    
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) = 0;

    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) = 0;

private:
    std::string device_name_;
    std::shared_ptr<rclcpp::Logger> logger_ = nullptr;
    rclcpp::Clock::SharedPtr clock_ = nullptr;
};

};  //namespace engibot_hardware

#endif // ENGIBOT_HARDWARE_REFERENCE_DEVICES_CAN_DEVICE_INTERFACE_HPP_
