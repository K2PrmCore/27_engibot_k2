#ifndef SHOOTER_CONTROLLER__SHOOTER_CONTROLLER_HPP_
#define SHOOTER_CONTROLLER__SHOOTER_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "engibot_controller_base/mechanism_controller_base.hpp"

namespace engibot_controller
{

// 发射机构 5 轴合并控制器：
// [0] pitch (DM-J4340-2EC-V1.1)
// [1] yaw   (DM-J4310-2EC-V1.1)
// [2] fric_left  (DJI，型号待定)
// [3] fric_right (DJI，型号待定)
// [4] trigger    (DJI，型号待定)
class ShooterController final : public MechanismControllerBase<5>
{
public:
    ShooterController();

private:
    using Base = MechanismControllerBase<5>;
    using Feedback = Base::Feedback;
    using JointCommands = Base::JointCommands;
    using CommandSnapshot = Base::CommandSnapshot;

    static constexpr std::size_t kPitch = 0;
    static constexpr std::size_t kYaw = 1;
    static constexpr std::size_t kFricLeft = 2;
    static constexpr std::size_t kFricRight = 3;
    static constexpr std::size_t kTrigger = 4;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    void stop_mechanism() override;
    bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const override;
    bool joint_required(std::size_t joint_index) const override;
    bool on_enter_running(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt) override;
    bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) override;

    bool fire_joints_online(const Feedback & feedback) const;
    void reset_fire_state();
    void update_head(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, bool dji_online,
        JointCommands & commands);
    bool update_friction_wheels(
        bool active, const Feedback & feedback, double dt, JointCommands & commands);
    void update_trigger(
        bool active, std::uint8_t fire_mode, bool fric_ready,
        const Feedback & feedback, double dt, JointCommands & commands);

    // 发射头参数与状态
    double max_pitch_rate_{1.5};
    double max_yaw_rate_{2.0};
    std::array<double, 2> pitch_limits_{-0.35, 0.35};
    std::array<double, 2> yaw_limits_{-1.57, 1.57};
    mit::JointGains<2> head_gains_{};
    std::array<double, 2> head_gravity_kd_{0.8, 0.5};
    double pitch_cos_gravity_torque_{0.0};
    double pitch_undocked_cos_gravity_torque_{0.0};
    std::array<double, 2> head_target_{};
    bool head_latched_{false};

    // 双摩擦轮参数与状态
    double friction_target_speed_{480.0};
    double friction_ready_speed_{315.0};
    double friction_speed_lpf_alpha_{0.15};
    double friction_kd_{0.02};
    double friction_ki_{0.05};
    double friction_max_i_effort_{0.15};
    double friction_anti_leak_effort_{0.005};
    std::array<double, 2> fric_vel_lpf_{};
    std::array<double, 2> fric_integral_{};
    bool fric_lpf_initialized_{false};

    // 拨弹盘参数与状态
    double step_angle_{0.0};
    double trigger_pos_kp_{18.0};
    double trigger_max_speed_{15.0};
    double trigger_deadband_rad_{0.01};
    double trigger_vel_kd_{0.8};
    double trigger_vel_ki_{1.5};
    double trigger_max_i_effort_{2.5};
    double trigger_stall_speed_threshold_{2.0};
    double trigger_stall_detect_s_{0.5};
    double trigger_unjam_speed_{8.0};
    double trigger_unjam_duration_s_{0.15};

    double trigger_origin_pos_{0.0};
    double trigger_target_pos_{0.0};
    bool trigger_latched_{false};
    double trigger_integral_{0.0};
    double block_time_s_{0.0};
    double unjam_elapsed_s_{0.0};
    bool unjamming_{false};
    std::uint8_t prev_fire_mode_{command_constants::kFireStop};
};

}  // namespace engibot_controller

#endif  // SHOOTER_CONTROLLER__SHOOTER_CONTROLLER_HPP_
