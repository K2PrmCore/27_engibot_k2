#ifndef ARM_MOTION_CONTROLLER__FOLLOW_STRATEGY_HPP_
#define ARM_MOTION_CONTROLLER__FOLLOW_STRATEGY_HPP_

#include <array>
#include <cstddef>

#include "arm_motion_controller/strategies/motion_strategy.hpp"

namespace engibot_arm_controller {

struct ArmFollowConfig {
    double trajectory_duration_s{0.5};
    double max_joint_velocity{0.5};
    std::array<double, ArmDof> lower_limit{};
    std::array<double, ArmDof> upper_limit{};
    std::array<double, ArmDof> max_velocity{};
};

class FollowStrategy final : public MotionStrategy {
public:
    bool configure(const ArmFollowConfig & config);

    void onEnter(const MotionState & state, const rclcpp::Time & now) override;
    bool update(
        const MotionState & state, const MotionTarget & target,
        const rclcpp::Time & now, double dt, MotionOutput & output) override;

private:
    struct Quintic {
        double a0{}, a1{}, a2{}, a3{}, a4{}, a5{};
        double elapsed_s{};
    };

    void plan_quintic(std::size_t i);
    void sample_quintic(std::size_t i, double goal, double dt);

    ArmFollowConfig config_{};
    std::array<Quintic, ArmDof> quintic_{};
    std::array<double, ArmDof> shadow_target_{};
    std::array<double, ArmDof> position_{};
    std::array<double, ArmDof> velocity_{};
    std::array<double, ArmDof> acceleration_{};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MOTION_CONTROLLER__FOLLOW_STRATEGY_HPP_
