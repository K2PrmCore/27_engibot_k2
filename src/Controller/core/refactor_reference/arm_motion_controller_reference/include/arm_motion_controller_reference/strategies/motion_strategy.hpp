#ifndef ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_MOTION_STRATEGY_HPP_
#define ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_MOTION_STRATEGY_HPP_

#include "arm_motion_controller_reference/strategies/motion_types.hpp"

#include <rclcpp/rclcpp.hpp>

namespace engibot_arm_controller{


class MotionStrategy {
public:
    virtual ~MotionStrategy() = default;

    virtual void onEnter(
        const MotionState& state,
        const rclcpp::Time & now) = 0;
        
    virtual void onExit() {}

    virtual bool update(
        const MotionState& state,
        const MotionTarget& target,
        const rclcpp::Time & now,
        double dt,
        MotionOutput& output) = 0;
};


}


#endif
