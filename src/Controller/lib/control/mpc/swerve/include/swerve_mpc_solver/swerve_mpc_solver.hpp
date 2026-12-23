#ifndef SWERVE_MPC_SOLVER__SWERVE_MPC_SOLVER_HPP_
#define SWERVE_MPC_SOLVER__SWERVE_MPC_SOLVER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "engibot_control/control/control_law_base.hpp"
#include "engibot_control/control/mpc/swerve/swerve_types.hpp"
#include "swerve_vehicle_mhe/swerve_vehicle_estimate.hpp"

namespace engibot_control::swerve_mpc
{

inline constexpr double prediction_dt = 0.010;
inline constexpr double default_power_limit_w = 292.0;  // 300 W 减去 8 W 裕量

struct Solution
{
    JointValues omega{};
    ModuleValues steer_theta{};
    JointValues accel{};  // 首个预测步内的施加加速度，单位：rad/s²
    JointValues effort_ff{};  // 单位：N·m
    JointValues torque_limit{};  // 单位：N·m
};

struct TrackingGains
{
    ModuleValues drive_kd{};
    ModuleValues steer_kp{};
    ModuleValues steer_kd{};
};

// 原始求解器状态码单独输出，与 compute() 的成功布尔值分开。
struct SolverDiagnostics
{
    int solver_status{-1};  // acados 原始状态码；0 表示成功，-1 表示未知或非法输入
};

using VelocityControlLaw = engibot_control::ControlLawBase<Feedback, BodyVelocity, Solution>;

class Solver final : public VelocityControlLaw
{
public:
    explicit Solver(double power_limit_w = default_power_limit_w);
    ~Solver() override;

    struct EstimateUse
    {
        bool applied{};
        std::size_t parameters{};
        double wheel_radius{};
        BodyVelocity body_velocity{};
    };

    void reset();
    // 下一次 compute 消费一次该估计，即使本次求解失败也会消费。
    bool stage_estimate(
        const swerve_mhe::SwerveVehicleEstimate & estimate, std::uint64_t generation,
        std::int64_t sampled_ns, std::int64_t now_ns, double timeout_s);
    const EstimateUse & estimate_use() const;

    bool compute(
        const Feedback & feedback, const BodyVelocity & target_velocity,
        double control_dt, Solution & solution) override;
    bool compute(
        const Feedback & feedback, const BodyVelocity & target_velocity,
        double control_dt, Solution & solution, SolverDiagnostics & diagnostics);

private:
    struct Workspace;
    std::unique_ptr<Workspace> workspace_;
};

// 在首个预测步内按计划年龄 age_s 无状态修正已接受计划。
// age_s 是解相对采样时刻的年龄而非控制周期，因此该函数保持纯函数性质。
bool tracking_effort(
    const Solution & solution, double age_s, const Feedback & feedback,
    const TrackingGains & gains, double power_limit_w, JointValues & effort);

}  // namespace engibot_control::swerve_mpc

#endif  // SWERVE_MPC_SOLVER__SWERVE_MPC_SOLVER_HPP_
