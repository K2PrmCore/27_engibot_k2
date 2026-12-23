#include <chrono>
#include <cmath>
#include <memory>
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
        serial_.setPort(declare_parameter<std::string>("serial_port", "/dev/imu"));
        serial_.setBaudrate(460800);
        auto timeout = serial::Timeout::simpleTimeout(1000);
        serial_.setTimeout(timeout);
        serial_.open();
        serial_.flushInput();

        const auto qos = rclcpp::SensorDataQoS().keep_last(1);
        publisher_ = create_publisher<sensor_msgs::msg::Imu>("/chassis/imu", qos);
        joints_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", qos, [this](const sensor_msgs::msg::JointState & msg) {
                for (std::size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
                    if (msg.name[i] == "gimbal_yaw_joint") {
                        yaw_rate_ = msg.velocity[i];
                        yaw_stamp_ = rclcpp::Time(msg.header.stamp);
                        break;
                    }
                }
            });
        timer_ = create_wall_timer(std::chrono::milliseconds(1), [this]() { read_imu(); });
    }

private:
    void read_imu()
    {
        unsigned char buffer[512];
        const auto size = yesense::read_available_bounded(serial_, buffer, sizeof(buffer));
        yesense::yis_out_data_t data{};
        if (decoder_.data_proc(buffer, size, &data) != analysis_ok ||
            !data.content.valid_flg || !data.content.gyro) {
            return;
        }
        const auto stamp = now();
        if (!std::isfinite(yaw_rate_) || yaw_stamp_.nanoseconds() <= 0 ||
            stamp < yaw_stamp_ || (stamp - yaw_stamp_).seconds() > timeout_s_) {
            return;
        }

        // ref 的 IMU 固定在云台，绕共同 +Z 轴扣除关节相对速度。
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = stamp;
        imu.header.frame_id = "dummy_link";
        imu.angular_velocity.z = data.gyro.z / 57.29577952383886 - yaw_rate_;
        // 仅提供平面偏航反馈，不能将云台姿态或加速度当作车体测量。
        imu.orientation_covariance[0] = -1.0;
        imu.linear_acceleration_covariance[0] = -1.0;
        publisher_->publish(imu);
    }

    const double timeout_s_{engibot_interfaces::default_timeout_s()};
    serial::Serial serial_;
    yesense::yesense_decoder decoder_;
    double yaw_rate_{};
    rclcpp::Time yaw_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ChassisImu>());
    rclcpp::shutdown();
    return 0;
}
