#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <hardware_interface/system_interface.hpp>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "mit.hpp"
#include "robot_model.hpp"
#include "snapshot.hpp"

namespace engibot_mujoco
{

class MujocoSystem final : public hardware_interface::SystemInterface
{
public:
    using CallbackReturn = hardware_interface::CallbackReturn;
    using ReturnType = hardware_interface::return_type;

    CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    ReturnType read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    ReturnType write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    using Clock = std::chrono::steady_clock;
    using Imu = sensor_msgs::msg::Imu;
    using Pose = geometry_msgs::msg::PoseStamped;

    struct Feedback
    {
        double position = 0.0;
        double velocity = 0.0;
        double effort = 0.0;
        double feedback_age = std::numeric_limits<double>::infinity();
        double error_label = 0.0;
    };

    struct Joint
    {
        std::string name;
        int qpos;
        int dof;
        MitLimits limits;
        MitCommand command{};
        Feedback feedback{};
        double motor_effort = 0.0;
        double steer_load_nm = 0.0;
        bool enabled = false;
        int startup_lock = -1;
    };

    struct DriveTelemetry
    {
        DriveTelemetry(rclcpp::Node & node, const std::string & topic,
            const mjModel & model, const std::vector<Joint> & joints);
        void record_step(const mjModel & model, const mjData & data);
        void publish(const mjModel & model, const mjData & data, const std::vector<Joint> & joints);
        int supporting_wheel(const mjModel & model, const mjContact & contact) const;

        struct Interval
        {
            std::int64_t control_count = 0;
            std::int64_t period_sum_ns = 0;
            std::int64_t period_max_ns = 0;
            int collision_count = 0;
            double collision_force_n = 0.0;
            double collision_peak_n = 0.0;
            double collision_peak_time = 0.0;
            int geom_a = -1;
            int geom_b = -1;
            std::array<double, 3> normal{};
            std::int64_t downward_wheel_contacts = 0;
            std::int64_t collision_steps = 0;
        } interval;

        realtime_tools::RealtimePublisher<Snapshot> publisher;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr geom_names;
        std::vector<int> wheel_by_body;
        std::array<std::size_t, wheel_bodies.size()> steering{};
    };

    void load_model();
    void clear_commands();
    void release_data();
    bool valid_state() const;
    ReturnType fail(const char * reason);
    void read_feedback();
    void publish_snapshot();
    void publish_chassis(const rclcpp::Time & time);

    ModelPtr model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::vector<Joint> joints_;
    bool active_ = false;
    bool fault_ = false;
    std::int64_t step_ns_ = 0;
    std::int64_t remainder_ns_ = 0;
    Clock::time_point last_feedback_{};

    int chassis_qpos_ = -1;
    int chassis_dof_ = -1;
    std::int64_t publish_elapsed_ns_ = 0;
    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<realtime_tools::RealtimePublisher<Snapshot>> snapshot_;
    std::unique_ptr<DriveTelemetry> telemetry_;
    double next_snapshot_time_ = 0.0;
    std::unique_ptr<realtime_tools::RealtimePublisher<Imu>> imu_;
    std::unique_ptr<realtime_tools::RealtimePublisher<Pose>> pose_;
};

}  // namespace engibot_mujoco
