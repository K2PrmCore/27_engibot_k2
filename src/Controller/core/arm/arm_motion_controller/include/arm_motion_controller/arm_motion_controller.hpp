#ifndef ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_
#define ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "arm_motion_controller/arm_motion_spec.hpp"
#include "arm_motion_controller/cartesian_motion.hpp"
#include "arm_motion_controller/joint_trajectory_motion.hpp"
#include "arm_controller_interface/arm_constants.hpp"
#include "engibot_controller_base/motion_controller_base.hpp"
#include "engibot_controller_base/upper_joint_states.hpp"

namespace engibot_arm_controller
{

class ArmMotionController final :
    public engibot_controller::MotionControllerBase<ArmMotionSpec>
{
public:
    using Base = engibot_controller::MotionControllerBase<ArmMotionSpec>;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    CallbackReturn on_error(const LifecycleState & state) override;

private:
    friend class ArmMotionControllerTestAccess;
    using Target = Base::Target;
    using Reference = Base::Reference;
    using CommandContext = Base::CommandContext;
    using Feedback = MotionState;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    void configure_cartesian();
    void configure_leader_input();
    bool update_joint_follow(
        const CommandContext & context, const Feedback & feedback, MotionOutput & output);
    CallbackReturn activate_controller() override;
    void deactivate_controller() override;
    void cleanup_controller() override;
    bool bind_interfaces();
    bool read_feedback(Feedback & feedback);
    bool read_target(
        const CommandContext & context, Target & target) override;
    bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) override;
    void on_invalid_command() override;
    void on_reference_rejected() override;
    void stop_motion();

    // 配置参数
    std::array<std::string, joint_count> joint_names_{};
    std::string model_urdf_path_;
    double feedback_timeout_s_{};

    // 状态接口绑定
    engibot_controller::UpperJointStates<joint_count> joint_states_;

    // 算法
    CartesianMotion cartesian_motion_;
    JointTrajectoryMotion joint_motion_;

    struct LeaderSample
    {
        JointTrajectoryTarget target{};
        engibot_controller::operator_command::TimePoint sampled_at{};
    };

    struct LeaderBuffer
    {
        realtime_tools::RealtimeBuffer<LeaderSample> latest;
        std::int64_t last_stamp_ns{0};  // 仅默认互斥回调组访问
    };
    std::shared_ptr<LeaderBuffer> leader_buffer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr leader_subscription_;
    double leader_timeout_s_{};
    double joint_follow_duration_s_{};
    engibot_controller::operator_command::TimePoint follow_after_{};
    bool following_{false};

    // 运行时状态
    std::uint64_t active_epoch_{0};
};

}  // namespace engibot_arm_controller

#endif  // ARM_MOTION_CONTROLLER__ARM_MOTION_CONTROLLER_HPP_
