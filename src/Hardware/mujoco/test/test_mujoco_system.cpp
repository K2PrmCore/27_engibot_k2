#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gtest/gtest.h>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "mit.hpp"
#include "snapshot.hpp"

namespace
{
using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using System = hardware_interface::SystemInterface;

TEST(Mit, JointSpaceEffort)
{
    const engibot_mujoco::MitLimits limits{-1.0, 1.0, 2.0, 10.0, 4.0, 1.0, 7.0};
    engibot_mujoco::MitCommand command{0.5, 1.0, 1.0, 2.0, 0.5, 0.0};
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, 0.25, -1.0), 0.0);
    command.enable = 1.0;
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, 0.25, -1.0), 2.5);
    command = {4.0, 5.0, 0.0, 9.0, 8.0, 1.0};
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, 0.0, 0.0), 6.0);
    command.effort = 9.0;
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, 0.0, 0.0), 7.0);
    command = {0.0, 0.0, -20.0, 4.0, 0.0, 1.0};
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, -1.0, 0.0), -6.0);
    command = {0.0, 0.0, -3.0, 0.0, 0.0, 1.0};
    EXPECT_DOUBLE_EQ(mit_effort(command, limits, 15.0, 50.0), -3.0);
}

template<class Interface>
Interface & find_handle(std::vector<Interface> & handles, const std::string & name)
{
    for (auto & handle : handles) {
        if (handle.get_name() == name) {
            return handle;
        }
    }
    throw std::runtime_error("Missing " + name);
}

class Simulation : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void start(const std::string & file, std::size_t count, const std::string & topic = "")
    {
        std::ifstream stream(std::string(TEST_URDF_DIR) + "/" + file);
        ASSERT_TRUE(stream);
        const std::string xml(std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{});
        auto systems = hardware_interface::parse_control_resources_from_urdf(xml);
        ASSERT_EQ(systems.size(), 1u);
        auto & info = systems.front();
        ASSERT_EQ(info.hardware_class_type, "engibot_mujoco/MujocoSystem");
        ASSERT_EQ(info.joints.size(), count);
        EXPECT_EQ(info.hardware_parameters.count("viewer_topic"), 0u);
        if (!topic.empty()) {
            info.hardware_parameters["viewer_topic"] = topic;
        }
        std::reverse(info.joints.begin(), info.joints.end());
        system = loader.createSharedInstance(info.hardware_class_type);
        ASSERT_EQ(system->on_init(info), CallbackReturn::SUCCESS);
        commands = system->export_command_interfaces();
        states = system->export_state_interfaces();
        ASSERT_EQ(commands.size(), count * 6);
        ASSERT_EQ(states.size(), count * 5);
        EXPECT_TRUE(std::isinf(state("joint_1/feedback_age")));
        ASSERT_EQ(system->on_configure(previous), CallbackReturn::SUCCESS);
        ASSERT_EQ(system->on_activate(previous), CallbackReturn::SUCCESS);
        for (const auto & joint : info.joints) {
            EXPECT_DOUBLE_EQ(state(joint.name + "/error_label"), 0.0);
            EXPECT_DOUBLE_EQ(state(joint.name + "/effort"), 0.0);
            EXPECT_DOUBLE_EQ(state(joint.name + "/position"), 0.0);
        }
    }

    double state(const std::string & name) { return find_handle(states, name).get_value(); }
    void set(const std::string & name, double value)
    {
        find_handle(commands, name).set_value(value);
    }

    void tick(std::chrono::nanoseconds duration)
    {
        const rclcpp::Duration period(duration);
        EXPECT_EQ(system->write(now, period), return_type::OK);
        now = now + period;
        EXPECT_EQ(system->read(now, period), return_type::OK);
    }

    pluginlib::ClassLoader<System> loader{"hardware_interface", "hardware_interface::SystemInterface"};
    std::shared_ptr<System> system;
    std::vector<hardware_interface::CommandInterface> commands;
    std::vector<hardware_interface::StateInterface> states;
    rclcpp_lifecycle::State previous;
    rclcpp::Time now{};
};

TEST_F(Simulation, OneStepForAllAxesAndFractionalPeriods)
{
    ASSERT_NO_FATAL_FAILURE(start("arm.urdf", 6));
    set("joint_1/enable", 1.0);
    set("joint_1/effort", 120.0);
    set("joint_6/enable", 1.0);
    set("joint_6/effort", -10.0);
    tick(600us);
    EXPECT_DOUBLE_EQ(state("joint_1/error_label"), 0.0);
    EXPECT_DOUBLE_EQ(state("joint_1/position"), 0.0);
    tick(400us);
    EXPECT_DOUBLE_EQ(state("joint_1/error_label"), 1.0);
    EXPECT_DOUBLE_EQ(state("joint_1/effort"), 97.0);
    EXPECT_DOUBLE_EQ(state("joint_6/effort"), -2.7);
    EXPECT_GT(state("joint_1/velocity"), 0.0);
    // From rest, one semi-implicit Euler step gives q = dt * v for every hinge.
    for (int i = 1; i <= 6; ++i) {
        const std::string name = "joint_" + std::to_string(i);
        EXPECT_NEAR(state(name + "/position"), 0.001 * state(name + "/velocity"), 1e-12);
    }
    const double position = state("joint_1/position");
    const double age = state("joint_1/feedback_age");
    std::this_thread::sleep_for(2ms);
    ASSERT_EQ(system->read(now, rclcpp::Duration(1ms)), return_type::OK);
    EXPECT_GT(state("joint_1/feedback_age"), age + 0.001);
    EXPECT_DOUBLE_EQ(state("joint_1/position"), position);
    set("joint_1/enable", 0.0);
    tick(100us);
    EXPECT_DOUBLE_EQ(state("joint_1/error_label"), 0.0);
    EXPECT_DOUBLE_EQ(state("joint_1/effort"), 0.0);
    EXPECT_DOUBLE_EQ(state("joint_1/position"), position);
}

TEST_F(Simulation, StopFaultAndReconfigure)
{
    ASSERT_NO_FATAL_FAILURE(start("arm.urdf", 6));
    set("joint_1/enable", 1.0);
    set("joint_1/effort", 2.0);
    tick(3ms);
    const double position = state("joint_1/position");
    EXPECT_GT(position, 0.0);
    ASSERT_EQ(system->on_deactivate(previous), CallbackReturn::SUCCESS);
    tick(1ms);
    EXPECT_DOUBLE_EQ(state("joint_1/position"), position);
    EXPECT_DOUBLE_EQ(state("joint_1/effort"), 0.0);
    ASSERT_EQ(system->on_activate(previous), CallbackReturn::SUCCESS);
    EXPECT_DOUBLE_EQ(find_handle(commands, "joint_1/enable").get_value(), 0.0);
    set("joint_1/enable", 1.0);
    set("joint_1/effort", std::numeric_limits<double>::quiet_NaN());
    EXPECT_EQ(system->write(now, rclcpp::Duration(1ms)), return_type::ERROR);
    EXPECT_DOUBLE_EQ(state("joint_1/effort"), 0.0);
    EXPECT_FALSE(std::isfinite(state("joint_1/error_label")));
    EXPECT_TRUE(std::isinf(state("joint_1/feedback_age")));
    ASSERT_EQ(system->on_error(previous), CallbackReturn::SUCCESS);
    ASSERT_EQ(system->on_configure(previous), CallbackReturn::SUCCESS);
    ASSERT_EQ(system->on_activate(previous), CallbackReturn::SUCCESS);
    EXPECT_DOUBLE_EQ(state("joint_1/position"), 0.0);
    EXPECT_DOUBLE_EQ(state("joint_1/error_label"), 0.0);
    ASSERT_EQ(system->on_deactivate(previous), CallbackReturn::SUCCESS);
    ASSERT_EQ(system->on_cleanup(previous), CallbackReturn::SUCCESS);
    ASSERT_EQ(system->on_shutdown(previous), CallbackReturn::SUCCESS);
}

TEST_F(Simulation, SnapshotStreamSurvivesReconfigureAndLossOfViewer)
{
    using engibot_mujoco::Snapshot;
    const std::string topic = "/test_mujoco/snapshot";
    auto node = std::make_shared<rclcpp::Node>("test_mujoco_snapshot");
    ASSERT_NO_FATAL_FAILURE(start("arm.urdf", 6, topic));
    for (int run = 0; run < 2; ++run) {
        if (run) {
            ASSERT_EQ(system->on_deactivate(previous), CallbackReturn::SUCCESS);
            ASSERT_EQ(system->on_cleanup(previous), CallbackReturn::SUCCESS);
            ASSERT_EQ(system->on_configure(previous), CallbackReturn::SUCCESS);
            ASSERT_EQ(system->on_activate(previous), CallbackReturn::SUCCESS);
        }
        set("joint_1/enable", 1.0);
        set("joint_1/effort", 2.0);
        std::vector<double> positions{0.0};
        std::vector<double> velocities{0.0};
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        // Each run gets a fresh volatile reader, so a queued frame from
        // before cleanup cannot pass for the first frame after reconfigure.
        Snapshot::ConstSharedPtr frame;
        auto sub = node->create_subscription<Snapshot>(topic, rclcpp::SensorDataQoS().keep_last(1),
            [&](Snapshot::ConstSharedPtr msg) { frame = msg; });
        while (!frame || frame->data.empty() || frame->data[0] < 0.01) {
            ASSERT_LT(std::chrono::steady_clock::now(), deadline);
            tick(1ms);
            positions.push_back(state("joint_1/position"));
            velocities.push_back(state("joint_1/velocity"));
            std::this_thread::sleep_for(1ms);
            rclcpp::spin_some(node);
        }
        ASSERT_EQ(frame->data.size(), 13u);
        const auto step = static_cast<std::size_t>(std::llround(frame->data[0] * 1000));
        ASSERT_LT(step, positions.size());
        EXPECT_DOUBLE_EQ(frame->data[1], positions[step]);
        EXPECT_DOUBLE_EQ(frame->data[7], velocities[step]);
    }
    const double position = state("joint_1/position");
    tick(10ms);
    EXPECT_NE(state("joint_1/position"), position);
    EXPECT_EQ(system->on_shutdown(previous), CallbackReturn::SUCCESS);
}

TEST_F(Simulation, MobileRobotGroundContactAndChassisFeedback)
{
    using Pose = geometry_msgs::msg::PoseStamped;
    using Imu = sensor_msgs::msg::Imu;
    ASSERT_NO_FATAL_FAILURE(start("robot.urdf", 15));
    auto node = std::make_shared<rclcpp::Node>("test_mujoco_chassis");
    Pose pose;
    Imu imu;
    const auto pose_sub = node->create_subscription<Pose>(
        "/engibot_mujoco/base_pose", rclcpp::SensorDataQoS(), [&](const Pose & msg) { pose = msg; });
    const auto imu_sub = node->create_subscription<Imu>(
        "/chassis/imu", rclcpp::SensorDataQoS(), [&](const Imu & msg) { imu = msg; });
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (pose_sub->get_publisher_count() == 0 || imu_sub->get_publisher_count() == 0) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline);
        std::this_thread::sleep_for(10ms);
    }

    for (const char * corner : {"front_left", "rear_left", "rear_right", "front_right"}) {
        const std::string name = std::string(corner) + "_wheel2steer_joint";
        set(name + "/enable", 1.0);
        set(name + "/effort", 3.0);
    }
    set("gimbal_yaw_joint/enable", 1.0);
    set("gimbal_yaw_joint/effort", 0.5);
    set("joint_6/enable", 1.0);
    set("joint_6/effort", 0.1);
    for (int i = 0; i < 60; ++i) {
        tick(5ms);
        std::this_thread::sleep_for(2ms);
        rclcpp::spin_some(node);
    }
    EXPECT_DOUBLE_EQ(state("front_left_wheel2steer_joint/effort"), 3.0);
    EXPECT_DOUBLE_EQ(state("front_left_steer2dummy_joint/error_label"), 0.0);
    EXPECT_DOUBLE_EQ(state("gimbal_yaw_joint/effort"), 0.5);
    EXPECT_DOUBLE_EQ(state("joint_6/effort"), 0.1);
    EXPECT_EQ(imu.header.frame_id, "dummy_link");
    EXPECT_TRUE(std::isfinite(imu.angular_velocity.z));
    EXPECT_GE(imu.angular_velocity_covariance[0], 0.0);
    EXPECT_EQ(imu.linear_acceleration_covariance[0], -1.0);
    EXPECT_EQ(pose.header.frame_id, "world");
    // R2 wheel centres are 62.383 mm below dummy_link. Allow compliance and pitch.
    EXPECT_NEAR(pose.pose.position.z, 0.12738268941546586, 0.02);
    EXPECT_GT(pose.pose.position.x, 0.005);
}
}  // namespace
