#ifndef ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_FOLLOW_STRATEGY_HPP_
#define ARM_MOTION_CONTROLLER_REFERENCE_STRATEGIES_FOLLOW_STRATEGY_HPP_

#include "arm_motion_controller_reference/strategies/motion_types.hpp"
#include "arm_motion_controller_reference/strategies/motion_strategy.hpp"

#include <string>
#include <vector>
#include <memory>
#include <cmath>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>

namespace engibot_arm_controller{

struct ArmFollowConfig {
  size_t dof = 6;
  double trajectory_duration = 0.5;     //轨迹时间
  double max_joint_velocity = 0.5;
  double sync_threshold = 0.05;         //同步阈值  sync->follow
  double desync_threshold = 0.5;        //follow->sync 
};

class FollowStrategy : public MotionStrategy{
public:
    ~FollowStrategy() = default;

    void onEnter(
        const MotionState & state,
        const rclcpp::Time & now) override;

    bool update(
        const MotionState & state,
        const MotionTarget & target,
        const rclcpp::Time & now,
        double dt,
        MotionOutput& output) override;

public:
    bool configure(const ArmFollowConfig & config = ArmFollowConfig{});


private:
    struct QuinticParams {
        double a0, a1, a2, a3, a4, a5;
    };

    std::vector<double> q_cmd_;
    std::vector<double> dq_cmd_;
    std::vector<double> ddq_cmd_;

    std::vector<double> shadow_target_pos_;
    std::vector<QuinticParams> params_;
    std::vector<rclcpp::Time> start_times_;
    std::vector<bool> is_tracking_;
    bool configured_ = false;
    ArmFollowConfig config_;

private:

    void sampleActiveQuintic(size_t i, const rclcpp::Time & now);
    void updateQuinticParams(size_t i, double goal, double duration);
    static double wrapDelta(double delta);


};


}


#endif
