#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <serial/serial.h>

#include "engibot_interfaces/timeouts.hpp"
#include "yesense_buffer_utils.hpp"
#include "yesense_decoder_comm.h"
#include "yesense_decoder.h"

class ChassisImu final : public rclcpp::Node
{
public:
    ChassisImu() : Node("chassis_imu")
    {
        serial_port_ = declare_parameter<std::string>("serial_port", "/dev/imu");
        timeout_s_ = declare_parameter<double>(
            "timeout_s", engibot_interfaces::default_timeout_s());
        const auto reconnect_ms = declare_parameter<std::int64_t>("reconnect_ms", 500);
        if (serial_port_.empty() || !std::isfinite(timeout_s_) || timeout_s_ <= 0.0 ||
            reconnect_ms <= 0) {
            throw std::invalid_argument("serial_port、timeout_s 或 reconnect_ms 参数无效");
        }
        reconnect_interval_ = std::chrono::milliseconds(reconnect_ms);
        // 云台偏航关节名：纯底盘台架没有云台时传空串，跳过云台角速度扣除。
        yaw_joint_ = declare_parameter<std::string>("gimbal_yaw_joint", "gimbal_yaw_joint");

        serial_.setPort(serial_port_);
        serial_.setBaudrate(460800);
        auto serial_timeout = serial::Timeout::simpleTimeout(100);
        serial_.setTimeout(serial_timeout);

        const auto qos = rclcpp::SensorDataQoS().keep_last(1);
        publisher_ = create_publisher<sensor_msgs::msg::Imu>("/chassis/imu", qos);
        joints_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", qos, [this](const sensor_msgs::msg::JointState & msg) {
                for (std::size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
                    if (msg.name[i] == yaw_joint_) {
                        yaw_rate_ = msg.velocity[i];
                        yaw_received_at_ = std::chrono::steady_clock::now();
                        break;
                    }
                }
            });

        try_open_serial();
        timer_ = create_wall_timer(std::chrono::milliseconds(1), [this]() { read_imu(); });
    }

private:
    void close_serial_quietly()
    {
        try {
            if (serial_.isOpen()) {
                serial_.close();
            }
        } catch (const std::exception &) {
        }
        // yesense_decoder 内部持有裸指针且未实现拷贝赋值，通过 unique_ptr 重建复位。
        decoder_ = std::make_unique<yesense::yesense_decoder>();
    }

    void try_open_serial()
    {
        last_open_attempt_ = std::chrono::steady_clock::now();
        try {
            serial_.open();
            serial_.flushInput();
            decoder_ = std::make_unique<yesense::yesense_decoder>();
            RCLCPP_INFO(get_logger(), "已打开底盘 IMU 串口 %s", serial_port_.c_str());
        } catch (const std::exception & error) {
            close_serial_quietly();
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "底盘 IMU 串口 %s 打开失败：%s；将自动重连",
                serial_port_.c_str(), error.what());
        }
    }

    void read_imu()
    {
        const auto steady_now = std::chrono::steady_clock::now();
        if (!serial_.isOpen()) {
            if (steady_now - last_open_attempt_ >= reconnect_interval_) {
                try_open_serial();
            }
            return;
        }

        unsigned char buffer[512];
        std::size_t size = 0;
        try {
            size = yesense::read_available_bounded(serial_, buffer, sizeof(buffer));
        } catch (const std::exception & error) {
            close_serial_quietly();
            last_open_attempt_ = steady_now;
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "底盘 IMU 串口 %s 读取异常：%s；正在重连",
                serial_port_.c_str(), error.what());
            return;
        }
        if (size == 0) {
            return;
        }

        yesense::yis_out_data_t data{};
        if (decoder_->data_proc(buffer, static_cast<unsigned int>(size), &data) != analysis_ok ||
            !data.content.valid_flg || !data.content.gyro) {
            return;
        }
        if (!yaw_joint_.empty() &&
            (!std::isfinite(yaw_rate_) ||
             yaw_received_at_ == std::chrono::steady_clock::time_point{} ||
             steady_now < yaw_received_at_ ||
             std::chrono::duration<double>(steady_now - yaw_received_at_).count() > timeout_s_)) {
            return;
        }

        // ref 的 IMU 固定在云台，绕共同 +Z 轴扣除关节相对速度。
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = now();
        imu.header.frame_id = "dummy_link";
        imu.angular_velocity.z = data.gyro.z / 57.29577952383886 -
            (yaw_joint_.empty() ? 0.0 : yaw_rate_);
        // 仅提供平面偏航反馈，不能将云台姿态或加速度当作车体测量。
        imu.orientation_covariance[0] = -1.0;
        imu.linear_acceleration_covariance[0] = -1.0;
        publisher_->publish(imu);
    }

    std::string serial_port_{"/dev/imu"};
    double timeout_s_{engibot_interfaces::default_timeout_s()};
    std::chrono::milliseconds reconnect_interval_{500};
    std::chrono::steady_clock::time_point last_open_attempt_{};
    serial::Serial serial_;
    std::unique_ptr<yesense::yesense_decoder> decoder_{
        std::make_unique<yesense::yesense_decoder>()};
    std::string yaw_joint_;
    double yaw_rate_{0.0};
    std::chrono::steady_clock::time_point yaw_received_at_{};
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<ChassisImu>());
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("chassis_imu"), "启动失败：%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
