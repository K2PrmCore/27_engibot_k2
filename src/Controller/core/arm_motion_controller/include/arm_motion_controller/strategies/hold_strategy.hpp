#ifndef HOLD_STRATEGY_HPP__
#define HOLD_STRATEGY_HPP__

#include "arm_motion_controller/strategies/motion_types.hpp"
#include "arm_motion_controller/strategies/motion_strategy.hpp"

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