#ifndef GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_
#define GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_

#include <array>
#include <cstdint>

#include "engibot_controller_base/mechanism_controller_base.hpp"
#include "gantry_controller/internal/cascade_pid.hpp"

namespace engibot_controller
{

class GantryController final : public MechanismControllerBase<2>
{
public:
    GantryController();

private:
    using Base = MechanismControllerBase<2>;
    using Feedback = Base::Feedback;
    using JointCommands = Base::JointCommands;
    using CommandSnapshot = Base::CommandSnapshot;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    void stop_mechanism() override;
    bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const override;
    bool on_enter_running(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt) override;
    bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) override;

    // x 轴（M3508+C620）沿用旧 2027_engibot gantry_controller 对接模式（模式 0）的
    // 串级 PID（算法在 internal/cascade_pid.hpp）：位置环 P -> v_ref（限幅 max_velocity）
    // -> 速度环 PI -> effort（限幅 max_effort，再按旧驱动的 kt/current_limit
    // 电流限幅折算一次）。执行器只收力矩/电流指令，kp/kd 接口写 0。

    mit::JointGains<2> hold_gains_{};
    std::array<double, 2> velocity_kd_{2.5, 2.5};
    // 软限位 [关节][min,max]，顺序 gantry_x_joint、gantry_y_joint；位置在限位窗外时
    // 只放行朝窗内的速度（与 shooter_controller 的 pitch/yaw 限位语义一致）。
    std::array<std::array<double, 2>, 2> position_limits_{{{-1.0e9, 1.0e9}, {-1.0e9, 1.0e9}}};
    double max_vx_{0.5};
    double max_vy_{0.5};
    Base::PositionHold hold_{};

    // Velocity 模式的积分位置目标：复刻旧 robot_input 的
    // target += stick * speed * dt（限幅到软限位），控制器再对目标跑位置环
    // （x 串级 PID / y MIT）。这样保持摇杆时目标持续领先实际位置，才有旧版的出力。
    std::array<double, 2> velocity_target_{};
    bool velocity_target_valid_{false};

    // x 轴串级 PID（旧 gantry.yaml 模式 0 对接参数）。
    double kp_pos_{11.0};
    double kp_vel_{2.0};
    double ki_vel_{0.03};
    double max_velocity_{1.0};
    double max_effort_{3.0};
    double soft_margin_{0.02};
    double kt_nm_per_a_{0.3};
    double current_limit_a_{5.0};
    // x 轴串级 PID 算法状态（积分在算法对象内）。
    CascadePid cascade_x_{};
};

}  // namespace engibot_controller

#endif  // GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_
