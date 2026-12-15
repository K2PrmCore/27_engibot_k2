#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "hardware/devices/dm_motor.hpp"

namespace
{
using namespace engibot_hardware;

// DMS3519 协议量程。直接给定反馈字节，避免用被测编码函数生成预期值。
can_frame feedback()
{
    can_frame frame{};
    frame.can_id = 0x11;
    frame.can_dlc = 8;
    frame.data[0] = 0x11;  // 已使能，从站 1
    frame.data[1] = 0x99;  // 0x9999 -> 2.5 rad
    frame.data[2] = 0x99;
    frame.data[3] = 0x99;  // 0x999 -> 40 rad/s
    frame.data[4] = 0x96;  // 0x666 -> -2 N·m
    frame.data[5] = 0x66;
    frame.data[6] = 30;
    frame.data[7] = 31;
    return frame;
}

void expect_mit(const can_frame& frame, double position, double velocity, double effort,
    double kp, double kd)
{
    const auto* data = frame.data;
    const int p = (data[0] << 8) | data[1];
    const int v = (data[2] << 4) | (data[3] >> 4);
    const int t = ((data[6] & 15) << 8) | data[7];
    const int k_p = ((data[3] & 15) << 8) | data[4];
    const int k_d = (data[5] << 4) | (data[6] >> 4);
    // 驱动截断到整数，各字段允许一个协议步长。
    EXPECT_NEAR(p * 25.0 / 65535 - 12.5, position, 25.0 / 65535);
    EXPECT_NEAR(v * 400.0 / 4095 - 200.0, velocity, 400.0 / 4095);
    EXPECT_NEAR(t * 20.0 / 4095 - 10.0, effort, 20.0 / 4095);
    EXPECT_NEAR(k_p * 500.0 / 4095, kp, 500.0 / 4095);
    EXPECT_NEAR(k_d * 5.0 / 4095, kd, 5.0 / 4095);
}

void expect_special(const can_frame& frame, uint8_t code)
{
    for (int i = 0; i < 7; ++i) {
        EXPECT_EQ(frame.data[i], 0xFF);
    }
    EXPECT_EQ(frame.data[7], code);
}

template<class Interface>
Interface& handle(std::vector<Interface>& interfaces, const std::string& name)
{
    for (auto& item : interfaces) {
        if (item.get_interface_name() == name) { return item; }
    }
    throw std::runtime_error("Missing interface " + name);
}

class DMMotorTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override
    {
        info.name = "test_joint";
        info.parameters = {
            {"slave_id", "0x01"}, {"master_id", "0x11"}, {"p_limit", "12.5"},
            {"v_limit", "200"}, {"t_limit", "10"}, {"max_kp", "500"}, {"max_kd", "5"}
        };
    }

    void start()
    {
        ASSERT_EQ(motor.initialize(node, info.name, info), CallbackReturn::SUCCESS);
        states = motor.export_state_interfaces();
        commands = motor.export_command_interfaces();
        set("enable", 1.0);
        ASSERT_EQ(motor.read(feedback()), CanReadResult::SUCCESS);
    }

    double state(const std::string& name) { return handle(states, name).get_value(); }
    void set(const std::string& name, double value) { handle(commands, name).set_value(value); }

    can_frame write()
    {
        std::unordered_map<uint32_t, can_frame> frames;
        EXPECT_EQ(motor.write(frames), CanWriteResult::SUCCESS);
        EXPECT_EQ(frames.size(), 1u);
        const auto frame = frames.at(0x01);
        EXPECT_EQ(frame.can_id, 0x01u);
        EXPECT_EQ(frame.can_dlc, 8);
        return frame;
    }

    std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("test_dm_motor");
    ComponentInfo info;
    DMMotor motor;
    std::vector<StateInterface> states;
    std::vector<CommandInterface> commands;
};

TEST_F(DMMotorTest, MissingMappingIsIdentity)
{
    start();
    EXPECT_DOUBLE_EQ(state("position"), 2.5);
    EXPECT_DOUBLE_EQ(state("velocity"), 40.0);
    EXPECT_DOUBLE_EQ(state("effort"), -2.0);
    set("position", -2.5);
    set("velocity", 40.0);
    set("effort", -2.0);
    set("kp", 100.0);
    set("kd", 2.0);
    expect_mit(write(), -2.5, 40.0, -2.0, 100.0, 2.0);
}

TEST_F(DMMotorTest, InvertedWithOffsetRoundTripAndPower)
{
    info.parameters.insert({{"direction", "-1"}, {"gear_ratio", "0.821"}, {"zero_offset_rad", "0.25"}});
    start();
    EXPECT_NEAR(state("position"), -2.74056029232643, 1e-12);
    EXPECT_NEAR(state("velocity"), -48.721071863581, 1e-12);
    EXPECT_NEAR(state("effort"), 1.642, 1e-12);
    EXPECT_NEAR(state("velocity") * state("effort"), -80.0, 1e-12);
    EXPECT_DOUBLE_EQ(state("temperature"), 30.0);
    EXPECT_DOUBLE_EQ(state("temperature_rotor"), 31.0);
    EXPECT_DOUBLE_EQ(state("error_label"), 1.0);
    for (const auto* name : {"position", "velocity", "effort"}) {
        set(name, state(name));
    }
    set("kp", 67.4041);
    set("kd", 1.348082);
    expect_mit(write(), 2.5, 40.0, -2.0, 100.0, 2.0);
}

TEST_F(DMMotorTest, ContinuousTargetUsesNearestJointTurnBeforeScaling)
{
    info.parameters.insert({{"direction", "1"}, {"gear_ratio", "0.821"},
        {"zero_offset_rad", "-0.25"}, {"position_continuous", "True"}});
    start();
    EXPECT_NEAR(state("position"), 3.34957369062119, 1e-12);
    EXPECT_NEAR(state("velocity"), 48.721071863581, 1e-12);
    EXPECT_NEAR(state("effort"), -1.642, 1e-12);
    set("position", -3.0);  // 最近等价目标为 2π - 3，而非 -3
    set("velocity", 220.0);
    set("effort", 4.105);
    set("kp", 100.0);
    set("kd", 2.0);
    expect_mit(write(), 2.44549513719444, 180.62, 5.0, 148.358927721014, 2.96717855442);
}

TEST_F(DMMotorTest, BoundedJointPreservesAbsoluteTargetAndClampsOnlyAfterConversion)
{
    info.parameters.insert({{"direction", "+1"}, {"gear_ratio", "2"},
        {"zero_offset_rad", "-0.5"}, {"position_continuous", "False"}});
    start();
    EXPECT_DOUBLE_EQ(state("position"), 1.5);
    set("position", -3.0);
    set("velocity", -40.0);
    set("effort", 12.0);
    set("kp", 600.0);
    set("kd", 8.0);
    expect_mit(write(), -6.5, -80.0, 6.0, 150.0, 2.0);
}

TEST_F(DMMotorTest, MotorLimitsAfterDirectionRatioAndOffset)
{
    info.parameters.insert({{"direction", "-1"}, {"gear_ratio", "0.821"}, {"zero_offset_rad", "0.25"}});
    start();
    set("position", -15.0);
    set("velocity", 260.0);
    set("effort", 9.0);
    set("kp", 400.0);
    set("kd", 4.0);
    expect_mit(write(), 12.5, -200.0, -10.0, 500.0, 5.0);
}

TEST_F(DMMotorTest, NeutralSpecialAndFaultFramesBypassPositionOffset)
{
    info.parameters.insert({{"direction", "-1"}, {"zero_offset_rad", "0.5"}});
    start();
    EXPECT_DOUBLE_EQ(state("position"), -2.0);
    expect_mit(write(), 0.0, 0.0, 0.0, 0.0, 0.0);
    set("effort", 1.0);
    expect_mit(write(), 0.0, 0.0, -1.0, 0.0, 0.0);
    set("effort", 0.0);
    set("kp", 10.0);
    expect_mit(write(), 0.5, 0.0, 0.0, 10.0, 0.0);
    set("enable", 0.0);
    expect_special(write(), 0xFD);
    set("enable", 1.0);
    auto frame = feedback();
    frame.data[0] = 0x01;
    ASSERT_EQ(motor.read(frame), CanReadResult::SUCCESS);
    expect_special(write(), 0xFC);
    frame.data[0] = 0x81;
    ASSERT_EQ(motor.read(frame), CanReadResult::SUCCESS);
    EXPECT_DOUBLE_EQ(state("error_label"), 8.0);
    expect_special(write(), 0xFB);
    frame.data[6] = 85;
    ASSERT_EQ(motor.read(frame), CanReadResult::SUCCESS);
    expect_special(write(), 0xFD);
}

TEST_F(DMMotorTest, InvalidFramesDoNotReplaceFeedback)
{
    start();
    auto frame = feedback();
    frame.data[1] = 0;
    frame.can_dlc = 7;
    EXPECT_EQ(motor.read(frame), CanReadResult::ERROR);
    frame.can_dlc = 8;
    frame.can_id = 0x12;
    EXPECT_EQ(motor.read(frame), CanReadResult::NOT_FOR_ME);
    frame.can_id = 0x11;
    frame.data[0] = 0x12;
    EXPECT_EQ(motor.read(frame), CanReadResult::NOT_FOR_ME);
    EXPECT_DOUBLE_EQ(state("position"), 2.5);
}

TEST_F(DMMotorTest, InvalidMappingFailsInitialization)
{
    const auto defaults = info.parameters;
    for (const auto& [key, value] : std::vector<std::pair<std::string, std::string>>{
        {"direction", "0"}, {"direction", "-2"}, {"direction", "true"}, {"direction", "1junk"},
        {"direction", "nan"}, {"gear_ratio", "0"}, {"gear_ratio", "-1"}, {"gear_ratio", "inf"},
        {"gear_ratio", "nan"}, {"gear_ratio", "0.821x"}, {"gear_ratio", "1e-200"},
        {"zero_offset_rad", "-inf"}, {"zero_offset_rad", "nan"}, {"zero_offset_rad", "1rad"},
        {"zero_offset_rad", ""}, {"position_continuous", "maybe"}}) {
        info.parameters = defaults;
        info.parameters[key] = value;
        EXPECT_EQ(motor.initialize(node, info.name, info), CallbackReturn::ERROR) << key << '=' << value;
    }
}

TEST_F(DMMotorTest, NonfiniteCommandsNeverReachQuantization)
{
    start();
    set("velocity", std::numeric_limits<double>::quiet_NaN());
    std::unordered_map<uint32_t, can_frame> frames;
    EXPECT_EQ(motor.write(frames), CanWriteResult::ERROR);
    EXPECT_TRUE(frames.empty());
    set("enable", std::numeric_limits<double>::quiet_NaN());
    expect_special(write(), 0xFD);
}

}  // namespace
