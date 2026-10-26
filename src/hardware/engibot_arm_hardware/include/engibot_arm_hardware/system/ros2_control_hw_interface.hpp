#ifndef ROS2_CONTROL_HW_INTERFACE_V2_HPP__
#define ROS2_CONTROL_HW_INTERFACE_V2_HPP__

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "engibot_arm_hardware/transport/SocketCAN_FD.hpp"
#include "engibot_arm_hardware/devices/can_device_interface.hpp"
#include "engibot_arm_hardware/devices/dm_motor_interface.hpp"

#include <atomic>
#include <mutex>
#include <realtime_tools/realtime_publisher.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int32.hpp"

#include "engibot_arm_hardware/msg/raw_can.hpp"

#include <unordered_map>
#include <vector>
#include <memory>
#include <thread>
#include <string>
#include <cstdint>
#include <cstddef>

#include <rclcpp/executors/single_threaded_executor.hpp>

namespace  engibot_arm_hardware{

using realtime_tools::RealtimePublisher;
using StateInterface = hardware_interface::StateInterface;
using HardwareInfo = hardware_interface::HardwareInfo;
using CallbackReturn = hardware_interface::CallbackReturn;
using CommandInterface = hardware_interface::CommandInterface;
using return_type = hardware_interface::return_type;

using SocketCANdriver = engibot_arm_hardware::SocketCanBus;
using CanIOResult = engibot_arm_hardware::CanIOResult;


class EngibotCanDeviceHardwareInterface : public hardware_interface::SystemInterface{

enum class CanReadMode{
    // READ_UNIQUE：按 CAN ID 去重，每个 ID 仅保留本次读取中最后收到的帧
    READ_UNIQUE,
    // READ_ALL：保留本次读取的全部帧，包括相同 CAN ID 的多帧
    READ_ALL,
};

public:
    EngibotCanDeviceHardwareInterface() = default;
    ~EngibotCanDeviceHardwareInterface();

    CallbackReturn on_init(const HardwareInfo & hardware_info) override;

    std::vector<StateInterface> export_state_interfaces() override;
    std::vector<CommandInterface> export_command_interfaces() override;

    return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

private:
    // 该节点专门承载硬件层的 enable/zero 与调试通信。
    rclcpp::Node::SharedPtr communication_node_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor>
        communication_executor_;
    std::thread communication_spin_thread_;

    const rclcpp::Node::SharedPtr & get_node() const
    {
        return communication_node_;
    }

    // 协调非实时话题回调与生命周期清理，避免它们并发修改设备资源。
    std::mutex callback_mutex_;

    // 各达妙电机对象的共享指针；每个对象保存自己的配置、状态和命令。
    std::vector<std::shared_ptr<DMMotor>> devices_;

    // 各设备的配置，索引与 devices_ 中的设备一一对应。
    std::vector<ComponentInfo> device_configs_;

    // SocketCAN 驱动对象，负责本地 CAN 帧收发。
    std::shared_ptr<SocketCANdriver> socketcan_driver_=nullptr;

    // CAN 网络接口名称，可由硬件配置覆盖默认值。
    std::string can_port_ = "can1";

    // 各设备使能状态的调试发布器。
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>> device_enable_pubs_;

    // 各设备连续未成功处理反馈帧的 read() 周期数；不是精确的总线丢包数。
    std::vector<int> device_read_lost_counts_;

    // 归零请求订阅；收到 true 时调用设备 zero()，请求的保持和执行由设备层处理。
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr zero_position_sub_ = nullptr;

    // 使能请求订阅：true 请求使能，false 请求失能；不代表电机实际状态已确认。
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_device_sub_ = nullptr;

    // enable_device_sub_ 订阅的话题名称。
    std::string enable_device_topic_ = "enable";
    // zero_position_sub_ 订阅的话题名称。
    std::string zero_position_topic_ = "zero";

    // 错误处理与资源清理相关配置。

    // 失能设备时发送失能帧的次数，增加这个参数是因为有些设备在失能时可能会丢帧，所以可以发送多次失能帧来增加成功率
    size_t disable_send_times_ = 5;

    // 每次发送失能帧之间的时间间隔，单位毫秒
    int disable_send_interval_ms_ = 1;

    void zero_position_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void enable_device_callback(const std_msgs::msg::Bool::SharedPtr msg);

    /**
     * @brief 向所有设备发送失能帧，用于停用、错误处理和资源清理；发送不等于已确认失能。
     * 
     */
    void force_disable_all_device();

    /**
     * @brief 发送一帧 CAN 数据并处理驱动返回结果；不确认电机是否收到或执行。
     * 
     * @param frame 待发送的经典 CAN 帧。
     */
    void send_can_frame(const struct can_frame& frame);

    /**
     * @brief 混合通用配置和设备专用配置，设备专用配置优先级更高，将 general_config 中的键值对
     * 添加到 specific_config 中，除非 specific_config 已经包含该键
     */
    void mix_config(const std::unordered_map<std::string, std::string>& general_config, std::unordered_map<std::string, std::string>& specific_config);

    // 调试发布开关；发布器需在配置阶段创建后才能使用。
    bool debug_ = false;

    // 上次 read()/write() 的计时时刻，用于计算相邻调用的时间间隔。
    rclcpp::Time last_read_time_;
    rclcpp::Time last_write_time_;

    // CAN 接收策略：保留全部帧，或按 CAN ID 仅保留本次读取的最新帧。
    CanReadMode can_read_mode_ = CanReadMode::READ_UNIQUE;

    // 实时调试发布器：调用间隔（interval）、原始帧（raw frame）、执行耗时（time_use）。
    // 四个时间指标以秒为单位；RawCan 不表示电机已收到或执行命令。
    
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> write_time_interval_publishers_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> read_time_interval_publishers_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<engibot_arm_hardware::msg::RawCan>> read_can_frame_publisher_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<engibot_arm_hardware::msg::RawCan>> write_can_frame_publisher_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> read_time_use_publishers_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> write_time_use_publishers_ = nullptr;

    // 跨周期复用收发容器，减少临时对象和部分内存分配；不保证完全无堆分配。
    std::vector<can_frame> read_frames_;
    std::unordered_map<uint32_t, struct can_frame> write_frames_to_send_;

    // 各设备关注的接收 CAN ID 及其派生分发表；这里 header 指 CAN ID，不是图传帧头。
    // 设备索引 -> 关注的 CAN ID 列表；空列表表示交由设备自行筛选所有帧。
    std::vector<std::vector<uint16_t>> device_target_receive_headers_;
    // CAN ID -> 需要处理该 ID 的设备索引列表。
    std::unordered_map<uint16_t, std::vector<size_t>> header_device_dispatch_map_;
    // 需要接收所有帧进行判断的设备索引。
    std::vector<size_t> device_indices_accept_all_frames_;

    // 各设备本次 read() 是否至少成功处理一帧（设备 read() 返回 SUCCESS）。
    std::vector<bool> device_received_target_frame_in_cycle_;

    // 辅助函数：解析接收 ID 筛选配置、构建分发表、处理 CAN 收发结果。
    CallbackReturn parse_target_receive_headers_param(
        const std::unordered_map<std::string, std::string>& parameters,
        std::vector<uint16_t>& headers,
        const std::string& device_name
    );
    void rebuild_receive_dispatch_cache();
    void handle_can_send_result(
        CanIOResult send_result,
        const struct can_frame& frame,
        const char* context
    );
    static uint32_t normalize_can_header(canid_t can_id);
};

} // namespace engibot_arm_hardware

#endif // ROS2_CONTROL_HW_INTERFACE_V2_HPP__
