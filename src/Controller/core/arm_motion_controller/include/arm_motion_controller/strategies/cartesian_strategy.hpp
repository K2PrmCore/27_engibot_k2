#ifndef CARTESIAN_STRATEGY_HPP__
#define CARTESIAN_STRATEGY_HPP__

#include "arm_motion_controller/strategies/motion_types.hpp"
#include "arm_motion_controller/strategies/motion_strategy.hpp"

#include "arm_dynamics/cartesian_solver.hpp"

namespace engibot_arm_controller
{

struct CartesianConfig {
    std::string tip_link;

    double dls_lambda{};
    double position_gain{};
    double rotation_gain{};

    std::array<double, MotionDof> joint_velocity_limit{};
    double soft_limit_margin{};     //软限位边距    允许按限速向内恢复，不强制一下跳回软边界

};


class CartesianStrategy : public MotionStrategy{
public:
    ~CartesianStrategy() = default;

    void onEnter(
        const MotionState & state,
        const rclcpp::Time & now) override;

    bool update(
        const MotionState & state,
        const MotionTarget & target,
        const rclcpp::Time & now,
        double dt,
        MotionOutput& output) override;

    bool configure(
        const CartesianConfig & config,
        const std::string & model_urdf_path,
        const std::string & dynamic_param_path,
        const std::vector<std::string> & joint_names,
        std::string & error);



private:
    //for pinocchio
    ArmDynamicsModel pinocchio_model_;
    std::string model_urdf_path_;
    // std::string dynamic_pram_path_;
    
    CartesianConfig config_{};

    //for cartesian computition logic
    //need to save it using in next period
    ArmDynamicsModel::JointVector q_ref_;
    pinocchio::SE3 target_pose_;

    bool first_target_pose_ref_ready_{false};
    bool dynamic_model_ready_{false};






};

}



#endif
