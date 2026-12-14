#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <controller_interface/controller_interface.hpp>
#include <gtest/gtest.h>
#include <hardware_interface/handle.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "engibot_arm_controller_interface/arm_reference.hpp"
#include "engibot_arm_controller_interface/srv/set_arm_mode.hpp"
#include "engibot_arm_controller_interface/srv/set_motion_strategy.hpp"

namespace engibot_arm_controller {
namespace {

using namespace std::chrono_literals;
using Mit = controller_interface::ChainableControllerInterface;
using Motion = controller_interface::ControllerInterface;
using ReturnType = controller_interface::return_type;
using SetArmMode = engibot_arm_controller_interface::srv::SetArmMode;
using SetMotionStrategy = engibot_arm_controller_interface::srv::SetMotionStrategy;
using JointState = sensor_msgs::msg::JointState;

class ArmControllersTest : public ::testing::Test {
protected:
    void SetUp() override { rclcpp::init(0, nullptr); }
    void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(ArmControllersTest, ChainedFollowWithMockHardware)
{
    const std::vector<std::string> joints{
        "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
    std::array<double, ArmDof * 6> commands{};
    std::array<double, ArmDof * 5> states{};
    std::vector<hardware_interface::CommandInterface> command_handles;
    std::vector<hardware_interface::StateInterface> state_handles;
    pluginlib::ClassLoader<Mit> mit_loader(
        "controller_interface", "controller_interface::ChainableControllerInterface");
    pluginlib::ClassLoader<Motion> motion_loader(
        "controller_interface", "controller_interface::ControllerInterface");
    auto mit = mit_loader.createSharedInstance("arm_mit_controller/ArmMitController");
    auto motion = motion_loader.createSharedInstance("arm_motion_controller/ArmMotionController");
    ASSERT_EQ(mit->init("offline_mit"), ReturnType::OK);
    ASSERT_EQ(motion->init("offline_motion"), ReturnType::OK);
    const auto mit_node = mit->get_node();
    const auto motion_node = motion->get_node();
    mit_node->set_parameter(rclcpp::Parameter("joints", joints));
    motion_node->set_parameter(rclcpp::Parameter("joints", joints));
    motion_node->set_parameter(rclcpp::Parameter("mit_controller_name", "offline_mit"));
    for (const auto * name : {"locking_kp", "tracking_kp", "locking_kd", "tracking_kd",
                             "gravity_gains", "gravity_kd"}) {
        mit_node->set_parameter(rclcpp::Parameter(name, std::vector<double>(ArmDof, 1.0)));
    }
    ASSERT_EQ(mit->configure().label(), "inactive");
    ASSERT_EQ(motion->configure().label(), "inactive");

    const auto command_names = mit->command_interface_configuration().names;
    const auto state_names = mit->state_interface_configuration().names;
    ASSERT_EQ(command_names.size(), commands.size());
    ASSERT_EQ(state_names.size(), states.size());
    for (std::size_t i = 0; i < commands.size(); ++i) {
        const auto & name = command_names[i];
        const auto split = name.find('/');
        command_handles.emplace_back(name.substr(0, split), name.substr(split + 1), &commands[i]);
    }
    for (std::size_t i = 0; i < states.size(); ++i) {
        const auto & name = state_names[i];
        const auto split = name.find('/');
        state_handles.emplace_back(name.substr(0, split), name.substr(split + 1), &states[i]);
    }

    auto references = mit->export_reference_interfaces();
    const auto reference_names = motion->command_interface_configuration().names;
    ASSERT_EQ(references.size(), ArmDof * 2 + 1);
    ASSERT_EQ(references.size(), reference_names.size());
    std::vector<hardware_interface::LoanedCommandInterface> mit_commands, motion_commands;
    std::vector<hardware_interface::LoanedStateInterface> mit_states, motion_states;
    for (auto & handle : command_handles) {
        mit_commands.emplace_back(handle);
    }
    for (auto & handle : state_handles) {
        mit_states.emplace_back(handle);
        if (handle.get_interface_name() != "effort") {
            motion_states.emplace_back(handle);
        }
    }
    // 故意反序借用，检查 MIT 实例名和包含斜杠的接口名。
    for (std::size_t i = references.size(); i-- > 0;) {
        EXPECT_EQ(references[i].get_name(), reference_names[i]);
        motion_commands.emplace_back(references[i]);
    }
    mit->assign_interfaces(std::move(mit_commands), std::move(mit_states));
    motion->assign_interfaces(std::move(motion_commands), std::move(motion_states));
    ASSERT_EQ(mit_node->activate().label(), "active");
    ASSERT_EQ(motion_node->activate().label(), "active");

    auto source = std::make_shared<rclcpp::Node>("offline_arm_source");
    auto mode = source->create_client<SetArmMode>("/offline_mit/set_mode");
    auto strategy = source->create_client<SetMotionStrategy>("/offline_motion/set_motion_strategy");
    auto publisher = source->create_publisher<JointState>("/offline_motion/follow_target", 1);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(source);
    executor.add_node(mit_node->get_node_base_interface());
    executor.add_node(motion_node->get_node_base_interface());
    ASSERT_TRUE(mode->wait_for_service(2s));
    ASSERT_TRUE(strategy->wait_for_service(2s));
    const auto set_mode = [&](std::uint8_t value) {
        auto request = std::make_shared<SetArmMode::Request>();
        request->mode = value;
        auto future = mode->async_send_request(request);
        return executor.spin_until_future_complete(future, 2s) == rclcpp::FutureReturnCode::SUCCESS &&
            future.get()->accepted;
    };
    const auto set_strategy = [&](std::uint8_t value) {
        auto request = std::make_shared<SetMotionStrategy::Request>();
        request->strategy = value;
        auto future = strategy->async_send_request(request);
        return executor.spin_until_future_complete(future, 2s) == rclcpp::FutureReturnCode::SUCCESS &&
            future.get()->accepted;
    };
    const auto tick = [](const auto & controller) {
        EXPECT_EQ(controller->update(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.01)), ReturnType::OK);
    };

    // 没有上游帧时，重力和锁姿均可独立工作。
    for (std::size_t i = 0; i < ArmDof; ++i) {
        states[i * 5] = 0.03 * (i + 1);
        states[i * 5 + 4] = 1.0;
    }
    ASSERT_TRUE(set_mode(SetArmMode::Request::MODE_GRAVITY));
    tick(mit);
    EXPECT_DOUBLE_EQ(commands[3], 0.0);
    EXPECT_DOUBLE_EQ(commands[5], 1.0);
    EXPECT_TRUE(std::isfinite(commands[8]));
    ASSERT_TRUE(set_mode(SetArmMode::Request::MODE_LOCK));
    tick(mit);
    EXPECT_DOUBLE_EQ(commands[3], 1.0);
    ASSERT_EQ(mit_node->deactivate().label(), "inactive");
    ASSERT_TRUE(mit->set_chained_mode(true));
    ASSERT_EQ(mit_node->activate().label(), "active");
    ASSERT_TRUE(set_mode(SetArmMode::Request::MODE_LOCK));
    tick(mit);

    JointState target;
    target.name.assign(joints.rbegin(), joints.rend());
    target.position = {0.3, 0.3, 0.3, -0.2, 0.3, 1.0};
    const auto wait_for_frame = [&]() {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            publisher->publish(target);
            executor.spin_some();
            tick(motion);
            if (references.back().get_value() > 0.0) {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    };
    tick(motion);
    EXPECT_TRUE(std::isnan(references.back().get_value()));
    ASSERT_TRUE(set_strategy(SetMotionStrategy::Request::FOLLOW));
    tick(motion);
    EXPECT_TRUE(std::isnan(references.back().get_value()));
    states[5 * 5 + 3] = std::numeric_limits<double>::infinity();
    publisher->publish(target);
    executor.spin_some();
    tick(motion);
    EXPECT_TRUE(std::isnan(references.back().get_value()));
    states[5 * 5 + 3] = 0.0;
    ASSERT_TRUE(wait_for_frame());
    for (std::size_t i = 0; i < ArmDof; ++i) {
        EXPECT_DOUBLE_EQ(references[i * 2].get_value(), states[i * 5]);
        EXPECT_DOUBLE_EQ(references[i * 2 + 1].get_value(), 0.0);
    }
    const double first_sequence = references.back().get_value();
    states[5 * 5 + 3] = 0.11;
    tick(motion);
    EXPECT_DOUBLE_EQ(references.back().get_value(), first_sequence);
    states[5 * 5 + 3] = 0.0;
    for (int cycle = 0; cycle < 100; ++cycle) {
        tick(motion);
    }
    EXPECT_GT(references[0].get_value(), states[0] + 0.1);
    EXPECT_DOUBLE_EQ(references.back().get_value(), first_sequence + 100.0);

    // 锁姿期间上游已经跑远，进入 Tracking 后的第二帧仍从实测同步。
    ASSERT_TRUE(set_mode(SetArmMode::Request::MODE_TRACKING));
    tick(mit);
    EXPECT_DOUBLE_EQ(references.back().get_value(), sync_reference_sequence);
    for (int cycle = 0; cycle < 3; ++cycle) {
        tick(motion);
        tick(mit);
        EXPECT_NEAR(commands[0], states[0], 0.005);
    }
    double last_sequence{};
    for (int cycle = 0; cycle < 40; ++cycle) {
        tick(motion);
        last_sequence = references.back().get_value();
        tick(mit);
    }
    EXPECT_GT(commands[0], states[0]);
    const double previous = commands[0];
    references[0].set_value(1.0);
    references.back().set_value(last_sequence + 1.0);
    tick(mit);
    EXPECT_DOUBLE_EQ(commands[0], previous);

    // 目标和参考均过期后只锁一次，恢复发布不自动重入 Tracking。
    std::this_thread::sleep_for(250ms);
    tick(motion);
    EXPECT_TRUE(std::isnan(references.back().get_value()));
    states[0] = 0.2;
    tick(mit);
    EXPECT_DOUBLE_EQ(commands[0], 0.2);
    states[0] = 0.3;
    ASSERT_TRUE(wait_for_frame());
    tick(mit);
    EXPECT_DOUBLE_EQ(commands[0], 0.2);
    const double recovered = references.back().get_value();
    ASSERT_TRUE(set_strategy(SetMotionStrategy::Request::IDLE));
    tick(motion);
    EXPECT_DOUBLE_EQ(references.back().get_value(), recovered);
    ASSERT_TRUE(set_mode(SetArmMode::Request::MODE_DISABLE));
    EXPECT_FALSE(set_mode(SetArmMode::Request::MODE_GRAVITY));
    tick(mit);
    for (double command : commands) {
        EXPECT_DOUBLE_EQ(command, 0.0);
    }

    ASSERT_EQ(motion_node->deactivate().label(), "inactive");
    ASSERT_EQ(mit_node->deactivate().label(), "inactive");
    ASSERT_TRUE(mit->set_chained_mode(false));
    ASSERT_TRUE(mit->set_chained_mode(true));
    ASSERT_EQ(mit_node->activate().label(), "active");
    ASSERT_EQ(motion_node->activate().label(), "active");
    tick(motion);
    EXPECT_TRUE(std::isnan(references.back().get_value()));
    ASSERT_TRUE(set_strategy(SetMotionStrategy::Request::FOLLOW));
    ASSERT_TRUE(wait_for_frame());
    EXPECT_GT(references.back().get_value(), recovered);
    ASSERT_EQ(motion_node->deactivate().label(), "inactive");
    ASSERT_EQ(mit_node->deactivate().label(), "inactive");
    motion->release_interfaces();
    mit->release_interfaces();
}

}  // namespace
}  // namespace engibot_arm_controller
