#include "arm_motion_controller_reference/strategies/hold_strategy.hpp"

namespace engibot_arm_controller{

void HoldStrategy::onEnter(
    const MotionState& state,
    const rclcpp::Time & now)
{
    hold_position_ = state.position;
}

bool HoldStrategy::update(
        const MotionState& state,
        const MotionTarget & target,
        const rclcpp::Time & now,
        double dt,
        MotionOutput& output){

            output = MotionOutput{};
            output.position = hold_position_;
            output.velocity.fill(0.0);
            output.valid = true;
            return true;
}


}

