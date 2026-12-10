#ifndef ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_HOLD_STRATEGY_HPP_
#define ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_HOLD_STRATEGY_HPP_

#include "arm_motion_controller_reference/strategies/motion_types.hpp"
#include "arm_motion_controller_reference/strategies/motion_strategy.hpp"

namespace engibot_arm_controller{


class HoldStrategy : public MotionStrategy{
public:
    ~HoldStrategy() = default;

    void onEnter(
            const MotionState& state,
            const rclcpp::Time & now) override;

    bool update(
        const MotionState& state,
        const MotionTarget & target,
        const rclcpp::Time & now,
        double dt,
        MotionOutput& output) override;

private:
    std::array<double, MotionDof> hold_position_{};

};


}


#endif