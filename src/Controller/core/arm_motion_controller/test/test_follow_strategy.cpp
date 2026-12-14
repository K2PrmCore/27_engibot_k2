#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "arm_motion_controller/strategies/follow_strategy.hpp"

namespace engibot_arm_controller {

TEST(FollowStrategyTest, LimitedRevoluteMotionAndResync)
{
    ArmFollowConfig config;
    config.lower_limit.fill(-3.2);
    config.upper_limit.fill(3.2);
    config.max_velocity.fill(2.0);
    config.max_velocity[1] = 0.25;
    config.trajectory_duration_s = 0.1;
    config.max_joint_velocity = 0.5;
    FollowStrategy follow;
    ASSERT_TRUE(follow.configure(config));

    constexpr double dt = 0.01;
    const rclcpp::Time time{};
    MotionState state;
    state.position[0] = 3.1;
    MotionTarget target;
    target.follow.valid = true;
    target.follow.position[0] = -3.1;
    target.follow.position[1] = 8.0;
    MotionOutput frame;
    follow.onEnter(state, time);
    ASSERT_TRUE(follow.update(state, target, time, dt, frame));
    EXPECT_EQ(frame.position, state.position);
    EXPECT_EQ(frame.velocity, state.velocity);

    for (int cycle = 0; cycle < 1500; ++cycle) {
        const auto previous = frame.position;
        ASSERT_TRUE(follow.update(state, target, time, dt, frame));
        ASSERT_TRUE(frame.valid);
        EXPECT_LE(frame.position[0], previous[0]);
        EXPECT_GE(frame.position[1], previous[1]);
        for (std::size_t i = 0; i < ArmDof; ++i) {
            const double limit = i == 1 ? 0.25 : 0.5;
            EXPECT_LE(std::abs(frame.position[i] - previous[i]), limit * dt + 1e-12);
            EXPECT_LE(std::abs(frame.velocity[i]), limit);
            EXPECT_GE(frame.position[i], config.lower_limit[i]);
            EXPECT_LE(frame.position[i], config.upper_limit[i]);
        }
    }
    EXPECT_DOUBLE_EQ(frame.position[0], -3.1);
    EXPECT_DOUBLE_EQ(frame.position[1], 3.2);

    // 已同步后改变近端目标，仍须逐周期限速。
    target.follow.position[0] = -3.06;
    for (int cycle = 0; cycle < 30; ++cycle) {
        const double previous = frame.position[0];
        ASSERT_TRUE(follow.update(state, target, time, dt, frame));
        EXPECT_LE(std::abs(frame.position[0] - previous), 0.5 * dt + 1e-12);
    }
    EXPECT_DOUBLE_EQ(frame.position[0], -3.06);

    state.position[0] = 0.8;
    follow.onEnter(state, time);
    ASSERT_TRUE(follow.update(state, target, time, dt, frame));
    EXPECT_EQ(frame.position, state.position);
    target.follow.position[5] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(follow.update(state, target, time, dt, frame));
    EXPECT_FALSE(frame.valid);
}

}  // namespace engibot_arm_controller
