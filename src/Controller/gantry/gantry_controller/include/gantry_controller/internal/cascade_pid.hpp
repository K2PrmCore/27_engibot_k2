#ifndef GANTRY_CONTROLLER__INTERNAL__CASCADE_PID_HPP_
#define GANTRY_CONTROLLER__INTERNAL__CASCADE_PID_HPP_

#include <algorithm>

namespace engibot_controller
{

// 串级 PID 位置控制：位置环 P -> 速度参考（限幅）-> 速度环 PI（积分钳位）-> 力矩限幅。
// 纯算法、header-only、无 ROS 依赖；行为复刻 2027_engibot gantry 模式 0（对接）的
// 实测实现，首个使用者为 gantry_controller 的 x 轴（M3508+C620，齿轮齿条）。
// 适用场景：执行器只接受力矩/电流指令（不具备电机侧 kp/kd 环，如 C620），
// 且负载含静摩擦/重力、需要积分项消除稳态误差——MIT 词汇表的 kp/kd 无法表达
// 该环路结构，应在控制器侧用本算法生成纯力矩指令（kp=kd=0 的合法 MIT 退化）。
struct CascadePidGains
{
    double kp_pos{0.0};        // 位置环 P：e_p -> v_ref
    double kp_vel{0.0};        // 速度环 P
    double ki_vel{0.0};        // 速度环 I（积分钳位 ±max_effort）
    double max_velocity{0.0};  // v_ref 限幅
    double max_effort{0.0};    // 速度环输出限幅（含积分钳位）
};

class CascadePid final
{
public:
    // 目标切换/退出模式时调用，防止旧积分造成输出跳变。
    void reset() { velocity_integral_ = 0.0; }

    // target 先钳到 [target_min, target_max]（调用方负责含 soft_margin）；
    // 到达边界且推入边界方向时 v_ref 归零并清积分，防止顶死累积。
    // effort_limit 为执行器侧限幅（如 kt_nm_per_a * current_limit_a）。
    double compute(
        double position, double target, double velocity,
        double target_min, double target_max,
        const CascadePidGains & gains, double effort_limit, double dt)
    {
        const double target_used = std::clamp(target, target_min, target_max);
        const double e_p = target_used - position;
        double v_ref = std::clamp(
            gains.kp_pos * e_p, -gains.max_velocity, gains.max_velocity);
        const bool at_low = position <= target_min;
        const bool at_high = position >= target_max;
        if ((v_ref > 0.0 && at_high) || (v_ref < 0.0 && at_low)) {
            v_ref = 0.0;
            velocity_integral_ = 0.0;
        }
        const double e_v = v_ref - velocity;
        velocity_integral_ = std::clamp(
            velocity_integral_ + gains.ki_vel * e_v * dt,
            -gains.max_effort, gains.max_effort);
        const double effort = std::clamp(
            gains.kp_vel * e_v + velocity_integral_,
            -gains.max_effort, gains.max_effort);
        return std::clamp(effort, -effort_limit, effort_limit);
    }

private:
    double velocity_integral_{0.0};
};

}  // namespace engibot_controller

#endif  // GANTRY_CONTROLLER__INTERNAL__CASCADE_PID_HPP_
