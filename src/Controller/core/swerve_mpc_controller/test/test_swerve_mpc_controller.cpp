#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <gtest/gtest.h>
#include <hardware_interface/handle.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace
{

using namespace std::chrono_literals;
using Controller = controller_interface::ControllerInterface;
using ReturnType = controller_interface::return_type;
using Twist = geometry_msgs::msg::TwistStamped;
using Imu = sensor_msgs::msg::Imu;

class SwerveMpcControllerTest : public ::testing::Test
{
protected:
    void SetUp() override { rclcpp::init(0, nullptr); }
    void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(SwerveMpcControllerTest, ChainedFramesWithMockInterfaces)
{
    std::array<double, 9> commands{};
    std::array<double, 28> states{};
    std::vector<hardware_interface::CommandInterface> command_handles;
    std::vector<hardware_interface::StateInterface> state_handles;
    pluginlib::ClassLoader<Controller> loader(
        "controller_interface", "controller_interface::ControllerInterface");
    auto controller = loader.createSharedInstance("swerve_mpc_controller/SwerveMpcController");
    ASSERT_EQ(controller->init("offline_mpc"), ReturnType::OK);
    const auto node = controller->get_node();
    node->set_parameter(rclcpp::Parameter("mit_controller_name", "offline_mit"));
    node->set_parameter(rclcpp::Parameter("cmd_topic", "/offline_mpc/target"));
    node->set_parameter(rclcpp::Parameter("imu_topic", "/offline_mpc/gyro"));
    ASSERT_EQ(controller->configure().label(), "inactive");

    const auto reference_names = controller->command_interface_configuration().names;
    const auto state_names = controller->state_interface_configuration().names;
    ASSERT_EQ(reference_names.size(), commands.size());
    ASSERT_EQ(state_names.size(), states.size());
    constexpr std::array corners{"front_left", "rear_left", "rear_right", "front_right"};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const std::string prefix = std::string("offline_mit/") + corners[i];
        EXPECT_EQ(reference_names[i], prefix + "_wheel2steer_joint/effort");
        EXPECT_EQ(reference_names[4 + i], prefix + "_steer2dummy_joint/effort");
    }
    EXPECT_EQ(reference_names.back(), "offline_mit/reference_sequence");

    for (std::size_t i = 0; i < commands.size(); ++i) {
        const auto & name = reference_names[i];
        command_handles.emplace_back("offline_mit", name.substr(name.find('/') + 1), &commands[i]);
    }
    for (std::size_t i = 0; i < states.size(); ++i) {
        const auto & name = state_names[i];
        const auto split = name.find('/');
        state_handles.emplace_back(name.substr(0, split), name.substr(split + 1), &states[i]);
    }
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (auto & handle : command_handles) {
        loaned_commands.emplace_back(handle);
    }
    for (auto & handle : state_handles) {
        loaned_states.emplace_back(handle);
    }
    controller->assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
    ASSERT_EQ(node->activate().label(), "active");

    auto source = std::make_shared<rclcpp::Node>("offline_mpc_input");
    auto target = source->create_publisher<Twist>("/offline_mpc/target", 1);
    auto gyro = source->create_publisher<Imu>("/offline_mpc/gyro", 1);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    Twist forward;
    forward.twist.linear.x = 0.5;

    // Mimic the MIT consumer clearing all nine slots after each update.
    const auto tick = [&]() {
        commands.fill(std::numeric_limits<double>::quiet_NaN());
        executor.spin_some();
        EXPECT_EQ(controller->update(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.001)),
                  ReturnType::OK);
    };
    const auto wait_for_frame = [&]() {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            target->publish(forward);
            gyro->publish(Imu{});
            tick();
            if (std::isfinite(commands.back()) && commands[0] > 0.0) {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    };

    // A command without a chassis yaw-rate sample must not produce a frame.
    for (int cycle = 0; cycle < 15; ++cycle) {
        target->publish(forward);
        tick();
        EXPECT_TRUE(std::isnan(commands.back()));
        std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(wait_for_frame());
    for (double value : commands) {
        EXPECT_TRUE(std::isfinite(value));
    }
    const double first = commands.back();
    EXPECT_EQ(first, std::trunc(first));
    ASSERT_TRUE(wait_for_frame());
    EXPECT_GT(commands.back(), first);

    const double last = commands.back();
    ASSERT_EQ(state_names[12], "front_left_wheel2steer_joint/feedback_age");
    states[12] = 0.2;
    tick();
    EXPECT_GT(commands.back(), last);
    const double released = commands.back();
    for (std::size_t j = 0; j < 8; ++j) {
        EXPECT_DOUBLE_EQ(commands[j], 0.0);
    }
    tick();
    EXPECT_TRUE(std::isnan(commands.back()));

    states[12] = 0.0;
    ASSERT_TRUE(wait_for_frame());
    EXPECT_GT(commands.back(), released);
    const double recovered = commands.back();
    ASSERT_EQ(node->deactivate().label(), "inactive");
    EXPECT_GT(commands.back(), recovered);
    for (std::size_t j = 0; j < 8; ++j) {
        EXPECT_DOUBLE_EQ(commands[j], 0.0);
    }
    const double deactivated = commands.back();
    ASSERT_EQ(node->activate().label(), "active");
    tick();
    EXPECT_TRUE(std::isnan(commands.back()));
    ASSERT_TRUE(wait_for_frame());
    EXPECT_GT(commands.back(), deactivated);
    ASSERT_EQ(node->deactivate().label(), "inactive");
    controller->release_interfaces();
    EXPECT_EQ(node->cleanup().label(), "unconfigured");
}

}  // namespace
