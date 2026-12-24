#ifndef ARM_CONTROLLER__ARM_CONTROLLER_HPP_
#define ARM_CONTROLLER__ARM_CONTROLLER_HPP_

#include <array>
#include <cstdint>
#include <string>

#include "arm_controller/internal/arm_types.hpp"
#include "arm_controller/internal/cartesian_motion.hpp"
#include "arm_controller/internal/joint_motion.hpp"
#include "arm_controller/internal/leader_receiver.hpp"
#include "arm_controller/internal/arm_solver.hpp"
#include "engibot_controller_base/mechanism_controller_base.hpp"

namespace engibot_controller
{

class ArmController final : public MechanismControllerBase<arm_joint_count>
{
public:
    ArmController();

private:
    using Base = MechanismControllerBase<arm_joint_count>;
    using Feedback = Base::Feedback;
    using JointCommands = Base::JointCommands;
    using CommandSnapshot = Base::CommandSnapshot;

    enum class OutputMode : std::uint8_t
    {
        Gravity,
        Hold,
        Tracking,
    };

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    void cleanup_mechanism() override;
    void stop_mechanism() override;
    bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const override;
    bool prepare_mechanism(
        const CommandSnapshot & snapshot, std::uint8_t mode,
        const Feedback & feedback, double dt) override;
    bool on_enter_running(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt) override;
    bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) override;

    bool update_joint_follow(
        const Feedback & feedback, double dt, ArmJointState & setpoint);
    bool compute_gravity_torque(
        const Feedback & feedback, std::array<double, arm_joint_count> & torque);
    void fill_mit_commands(
        OutputMode output_mode, const Feedback & feedback,
        const std::array<double, arm_joint_count> & gravity_torque,
        const ArmJointState & setpoint, JointCommands & commands);
    static ArmJointState to_joint_state(const Feedback & feedback);
    void stop_motion();

    std::array<std::string, arm_joint_count> joint_names_{};
    // solver_ 必须先于 cartesian_motion_ 声明，确保析构顺序安全。
    ArmSolver solver_;
    std::array<double, arm_joint_count> gravity_scale_{};

    mit::JointGains<arm_joint_count> hold_gains_{};
    mit::JointGains<arm_joint_count> tracking_gains_{};
    std::array<double, arm_joint_count> gravity_kd_{};

    CartesianMotion cartesian_motion_;
    JointMotion joint_motion_;
    bool cartesian_primed_{false};

    LeaderReceiver leader_receiver_;
    double leader_timeout_s_{0.2};
    double joint_follow_duration_s_{0.1};
    TimePoint follow_after_{};
    bool following_{false};

    Base::PositionHold hold_{};
};

}  // namespace engibot_controller

#endif  // ARM_CONTROLLER__ARM_CONTROLLER_HPP_
