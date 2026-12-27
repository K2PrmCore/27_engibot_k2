#include "swerve_mpc_solver/swerve_mpc_solver.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <optional>

#include "swerve_mpc_solver/wheel_observer.hpp"
#include "swerve_vehicle_mhe/model.hpp"

#include SWERVE_SOLVER_HEADER

namespace swerve_mpc_solver
{
namespace
{

// acados v0.6.0 导出函数与维度宏都带 OCP 名前缀。
#define JOIN_IMPL(a, b) a##b
#define JOIN(a, b) JOIN_IMPL(a, b)
#define OCP(suffix) JOIN(SWERVE_SOLVER_NAME, suffix)
#define DIM(suffix) JOIN(SWERVE_SOLVER_PREFIX, suffix)

static_assert(DIM(_NX) == wheel_state_size && DIM(_NU) == joint_count && DIM(_NP) == 47,
    "离散模型状态、控制与参数维度必须与共享底盘类型一致");
static_assert(DIM(_NY0) == 20 && DIM(_NY) == 20 && DIM(_NYN) == 11,
    "离散模型输出维度必须与参考布局一致");
static_assert(DIM(_NBX0) == 15 && DIM(_NBX) == joint_count && DIM(_NH0) == joint_count,
    "离散模型初始状态、控制与终端约束维度不匹配");
constexpr int horizon_steps = DIM(_N);
static_assert(horizon_steps == 12, "离散预测步数必须为 12");

using StageParameters = std::array<double, DIM(_NP)>;
using StageReference = std::array<double, DIM(_NY)>;
using Plan = std::array<JointValues, horizon_steps>;

// 参数块偏移与 model/params.py 保持一致。
constexpr int inertia = 0;
constexpr int target_v = 8;
constexpr int tau_0 = 11;
constexpr int viscous_b = 19;
constexpr int tau_c = 27;
constexpr int coulomb_scale = 35;
constexpr int power_limit = 37;
constexpr int u_scale = 38;
constexpr int radius = 46;
constexpr double drive_power_limit = 47.0;  // 已编译进离散模型
constexpr double power_tolerance = 1e-6;

template <typename Values>
bool all_finite(const Values & values)
{
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

std::size_t omega_index(std::size_t joint)
{
    return joint < module_count ? drive_omega + joint : steer_omega + joint - module_count;
}

double friction(const StageParameters & p, std::size_t joint, double omega)
{
    const double scale = p[coulomb_scale + joint / module_count];
    return p[viscous_b + joint] * omega +
        p[tau_c + joint] * std::tanh(omega / scale) + p[tau_0 + joint];
}

double nearest_steer_theta(double angle, double current_angle)
{
    const double delta = std::remainder(angle - current_angle, kPi);
    if (std::abs(std::abs(delta) - 0.5 * kPi) > 0.10) {
        return current_angle + delta;
    }
    const double positive = current_angle + 0.5 * kPi;
    const double negative = current_angle - 0.5 * kPi;
    const double difference = std::abs(positive) - std::abs(negative);
    if (std::abs(difference) <= 1e-12) {
        return angle >= current_angle ? positive : negative;
    }
    return difference < 0.0 ? positive : negative;
}

// 转向中心按左前、左后、右后、右前排列，与 params.py 的固定雅可比一致。
constexpr double hx = 0.180;
constexpr double hy = 0.185;
constexpr ModuleValues module_x{hx, -hx, -hx, hx};
constexpr ModuleValues module_y{hy, hy, -hy, -hy};
static_assert(prediction_dt == swerve_mhe::model::dt,
    "预测步长必须与共享底盘模型一致");
static_assert([] {
    for (std::size_t i = 0; i < module_count; ++i) {
        if (module_x[i] != swerve_mhe::model::mx[i] ||
            module_y[i] != swerve_mhe::model::my[i]) {
            return false;
        }
    }
    return true;
}(), "请按此模块几何重新生成车辆 MHE");

StageReference make_reference(
    const BodyVelocity & target_velocity, const WheelState & measured,
    const JointValues & omega_limit, double wheel_radius)
{
    StageReference y_ref{};
    std::copy(target_velocity.begin(), target_velocity.end(), y_ref.begin());
    for (std::size_t i = 0; i < module_count; ++i) {
        const double vx = target_velocity[0] - module_y[i] * target_velocity[2];
        const double vy = target_velocity[1] + module_x[i] * target_velocity[2];
        const double theta = nearest_steer_theta(std::atan2(vy, vx), measured[steer_theta + i]);
        const double omega = (vx * std::cos(theta) + vy * std::sin(theta)) / wheel_radius;
        y_ref[drive_omega + i] = std::clamp(omega, -omega_limit[i], omega_limit[i]);
        y_ref[steer_theta + i] = theta;
    }
    return y_ref;
}

// 功率模型 P(scale) = quadratic * scale^2 + linear * scale + idle，单位：W。
struct Power
{
    double quadratic{};
    double linear{};
    double idle{};

    void add(std::size_t joint, double effort, double omega)
    {
        const bool drive = joint < module_count;
        quadratic += (drive ? 0.8264462809917354 : 2.448979591836735) * effort * effort;
        linear += effort * omega;
        idle += (drive ? 0.060 : 0.015) * std::abs(omega) + 1.0;
    }

    double watts(double scale = 1.0) const
    {
        return (quadratic * scale + linear) * scale + idle;
    }
};

}  // namespace

struct Solver::Workspace
{
    OCP(_solver_capsule) capsule{};
    StageParameters p{};
    StageParameters nominal{};
    std::optional<swerve_mhe::SwerveVehicleEstimate> pending;
    Correction correction{Correction::Full};
    EstimateUse use{};
    JointValues torque_limit{};
    JointValues omega_limit{};
    WheelState measured{};
    WheelObserver observer{};
    Plan accepted_plan{};
    bool has_plan{false};
    double shift_s{};

    ~Workspace()
    {
        OCP(_acados_free)(&capsule);
    }

    JointValues nominal_accel(int stage, const WheelState & x, const StageReference & y_ref) const
    {
        JointValues accel{};
        if (has_plan) {
            const double source = std::min(stage + shift_s / prediction_dt, horizon_steps - 1.0);
            const int lower = static_cast<int>(source);
            const int upper = std::min(lower + 1, horizon_steps - 1);
            const double fraction = source - lower;
            for (std::size_t j = 0; j < joint_count; ++j) {
                accel[j] = (1.0 - fraction) * accepted_plan[lower][j] +
                    fraction * accepted_plan[upper][j];
            }
        } else {
            const double remaining = (horizon_steps - stage) * prediction_dt;
            for (std::size_t i = 0; i < module_count; ++i) {
                accel[i] = 2.0 * (y_ref[drive_omega + i] - x[drive_omega + i]) / remaining;
                accel[module_count + i] = 2.0 * (
                    (y_ref[steer_theta + i] - x[steer_theta + i]) / remaining -
                    x[steer_omega + i]) / remaining;
            }
        }
        return accel;
    }

    JointValues normalized_control(const WheelState & x, const JointValues & accel) const
    {
        JointValues u_normalized{};
        for (std::size_t j = 0; j < joint_count; ++j) {
            const double omega = x[omega_index(j)];
            const double tau_friction = friction(p, j, omega);
            const double scale = p[u_scale + j];
            const double lower = std::max({
                -scale, (-torque_limit[j] - tau_friction) / p[inertia + j],
                (-omega_limit[j] - omega) / prediction_dt});
            const double upper = std::min({
                scale, (torque_limit[j] - tau_friction) / p[inertia + j],
                (omega_limit[j] - omega) / prediction_dt});
            if (lower <= upper) {
                u_normalized[j] = std::clamp(accel[j], lower, upper) / scale;
            }
        }
        return u_normalized;
    }

    bool predict(int stage, WheelState & x, JointValues & u_normalized, WheelState & next)
    {
        // acados 把阶段参数与工作区绑定到生成的离散模型。
        auto & dynamics = capsule.discr_dyn_phi_fun[stage];
        ext_fun_arg_t input_types[]{COLMAJ, COLMAJ, IGNORE_ARGUMENT};
        ext_fun_arg_t output_types[]{COLMAJ};
        void * inputs[]{x.data(), u_normalized.data(), nullptr};
        void * outputs[]{next.data()};
        dynamics.evaluate(&dynamics, input_types, inputs, output_types, outputs);
        return all_finite(next);
    }

    // 过期的 acados 模型维度相同；构造时让每个轮先指向 X 再指向 Y，
    // 探测一次实际偏航角速度行来核对几何一致性。
    bool matches_geometry()
    {
        if (p[radius] != 0.065) {
            return false;
        }
        constexpr double sum_r2 = module_count * (hx * hx + hy * hy);
        for (std::size_t i = 0; i < module_count; ++i) {
            for (const bool lateral : {false, true}) {
                WheelState x{}, next{};
                JointValues u{};
                x[steer_theta + i] = lateral ? 0.5 * kPi : 0.0;
                u[i] = 0.01;
                if (!predict(0, x, u, next)) {
                    return false;
                }
                const double speed = p[radius] * next[drive_omega + i];
                const double yaw = (lateral ? module_x[i] : -module_y[i]) * speed / sum_r2;
                if (std::abs(speed) < 1e-10 || std::abs(next[2] - yaw) > 1e-10) {
                    return false;
                }
            }
        }
        return true;
    }

    bool correct(WheelState & x)
    {
        const auto & e = *pending;
        const auto accept = [&](std::size_t index, int offset, double value, double lo, double hi) {
            if (!e.parameter_identifiable[index]) {
                return true;
            }
            if (!(value >= lo && value <= hi)) {
                return false;
            }
            p[offset] = value;
            ++use.parameters;
            return true;
        };
        if (!accept(2, radius, e.wheel_radius, 0.02, 0.30)) {
            return false;
        }
        // 传递观测新息，保持传感器低通与逆运动学分支持有不变；
        // 两个编码器速度都必须使用本次求解选定的轮半径。
        x = measured;
        x[0] *= p[radius] / nominal[radius];
        x[1] *= p[radius] / nominal[radius];
        const bool states = correction != Correction::ParametersOnly;
        BodyVelocity old_fk{0.0, 0.0, e.measured_body_velocity[2]};
        for (std::size_t i = 0; i < module_count; ++i) {
            const int j = static_cast<int>(i);
            if (!accept(7 + i, viscous_b + j, e.drive_viscous[i], 0, 2) ||
                !accept(11 + i, tau_c + j, e.drive_coulomb[i], 0, 5) ||
                !accept(19 + i, viscous_b + 4 + j, e.steer_viscous[i], 0, 2) ||
                !accept(23 + i, tau_c + 4 + j, e.steer_coulomb[i], 0, 5) ||
                !accept(27 + i, tau_0 + j, e.drive_offset[i], -5, 5) ||
                !accept(31 + i, tau_0 + 4 + j, e.steer_offset[i], -5, 5)) {
                return false;
            }
            if (states) {
                const double speed = p[radius] * e.measured_wheel_omega[i];
                old_fk[0] += speed * std::cos(e.measured_steer_angle[i]) / module_count;
                old_fk[1] += speed * std::sin(e.measured_steer_angle[i]) / module_count;
                x[drive_omega + i] += e.wheel_omega[i] - e.measured_wheel_omega[i];
                if (correction != Correction::NoSteerAngle) {
                    x[steer_theta + i] += std::remainder(
                        e.steer_angle[i] - e.measured_steer_angle[i], 2.0 * kPi);
                }
                if (correction != Correction::NoSteerOmega) {
                    x[steer_omega + i] += e.steer_omega[i] - e.measured_steer_omega[i];
                }
            }
            if (std::abs(e.wheel_omega[i]) > omega_limit[i] ||
                std::abs(x[drive_omega + i]) > omega_limit[i] ||
                std::abs(e.steer_omega[i]) > omega_limit[module_count + i] ||
                std::abs(x[steer_omega + i]) > omega_limit[module_count + i]) {
                return false;
            }
        }
        for (std::size_t i = 0; i < old_fk.size(); ++i) {
            if (states) {
                x[i] += e.body_velocity[i] - old_fk[i];
            }
            const double limit = 2 * swerve_mhe::model::body_limit[i];
            if (std::abs(x[i]) > limit || std::abs(e.body_velocity[i]) > limit) {
                return false;
            }
        }
        // 仅参数模式下，没有可用参数就让本拍按标称模型求解。
        return (states || use.parameters > 0) && all_finite(x);
    }

    bool prepare(const BodyVelocity & target_velocity, WheelState & initial)
    {
        auto * config = capsule.nlp_config;
        auto * dims = capsule.nlp_dims;
        auto * in = capsule.nlp_in;
        auto * out = capsule.nlp_out;
        std::copy(target_velocity.begin(), target_velocity.end(), p.begin() + target_v);
        auto y_ref = make_reference(target_velocity, measured, omega_limit, p[radius]);
        if (ocp_nlp_constraints_model_set(config, dims, in, out, 0, "lbx", initial.data()) ||
            ocp_nlp_constraints_model_set(config, dims, in, out, 0, "ubx", initial.data())) {
            return false;
        }

        WheelState x = initial;
        for (int k = 0; k <= horizon_steps; ++k) {
            // 终端代价只消费 y_ref 的前 11 个元素。
            if (OCP(_acados_update_params)(&capsule, k, p.data(), p.size()) ||
                ocp_nlp_cost_model_set(config, dims, in, k, "yref", y_ref.data())) {
                return false;
            }
            ocp_nlp_out_set(config, dims, out, in, k, "x", x.data());
            if (k < horizon_steps) {
                auto u_normalized = normalized_control(x, nominal_accel(k, x, y_ref));
                ocp_nlp_out_set(config, dims, out, in, k, "u", u_normalized.data());
                WheelState next{};
                if (!predict(k, x, u_normalized, next)) {
                    return false;
                }
                x = next;
            }
        }
        return true;
    }

    bool read_solution(WheelState & initial, Solution & solution)
    {
        Plan plan{};
        for (int k = 0; k < horizon_steps; ++k) {
            ocp_nlp_out_get(capsule.nlp_config, capsule.nlp_dims, capsule.nlp_out,
                            k, "u", plan[k].data());
            for (std::size_t j = 0; j < joint_count; ++j) {
                plan[k][j] *= p[u_scale + j];
            }
            if (!all_finite(plan[k])) {
                return false;
            }
        }

        WheelState next{};
        auto u_normalized = normalized_control(initial, plan[0]);
        if (!predict(0, initial, u_normalized, next)) {
            return false;
        }
        Solution candidate{};
        candidate.torque_limit = torque_limit;
        std::copy_n(initial.begin() + steer_theta, module_count, candidate.steer_theta.begin());
        Power power;
        for (std::size_t j = 0; j < joint_count; ++j) {
            const auto index = omega_index(j);
            candidate.omega[j] = initial[index];
            candidate.accel[j] = (next[index] - initial[index]) / prediction_dt;
            candidate.effort_ff[j] = p[inertia + j] * candidate.accel[j] + friction(p, j, initial[index]);
            power.add(j, candidate.effort_ff[j], initial[index]);
            if (j + 1 == module_count && power.watts() > drive_power_limit + power_tolerance) {
                return false;
            }
        }
        if (!all_finite(candidate.accel) || !all_finite(candidate.effort_ff) ||
            !(power.watts() <= p[power_limit] + power_tolerance)) {
            return false;
        }
        plan[0] = candidate.accel;
        accepted_plan = plan;
        has_plan = true;
        shift_s = 0.0;
        solution = candidate;
        return true;
    }
};

Solver::Solver(double power_limit_w)
: Solver(power_limit_w, Correction::Full)
{
}

Solver::Solver(double power_limit_w, Correction correction)
{
    if (!std::isfinite(power_limit_w) || power_limit_w <= 0.0) {
        throw std::invalid_argument("power_limit_w 必须为有限正数");
    }
    workspace_ = std::make_unique<Workspace>();
    auto & w = *workspace_;
    w.correction = correction;
    auto & capsule = w.capsule;
    if (OCP(_acados_create)(&capsule) != ACADOS_SUCCESS) {
        throw std::runtime_error("创建底盘 acados 求解器失败");
    }
    // 调试用：运行时覆盖 QP 选项，环境变量 SWERVE_QP_OPTS="qp_warm_start=1;qp_iter_max=10"
    if (const char * overrides = std::getenv("SWERVE_QP_OPTS")) {
        const std::string text(overrides);
        std::size_t pos = 0;
        while (pos < text.size()) {
            const std::size_t end = text.find(';', pos);
            const std::string item = text.substr(
                pos, end == std::string::npos ? std::string::npos : end - pos);
            const std::size_t eq = item.find('=');
            if (eq != std::string::npos) {
                const std::string name = item.substr(0, eq);
                int value = std::atoi(item.substr(eq + 1).c_str());
                ocp_nlp_solver_opts_set(capsule.nlp_config, capsule.nlp_opts, name.c_str(), &value);
                std::fprintf(stderr, "[solver opts] %s=%d\n", name.c_str(), value);
            }
            if (end == std::string::npos) {
                break;
            }
            pos = end + 1;
        }
        std::fflush(stderr);
    }
    if (const char * cond_env = std::getenv("SWERVE_QP_COND_N")) {
        const int cond_n = std::atoi(cond_env);
        if (cond_n >= 1 && cond_n <= 12) {
            OCP(_acados_update_qp_solver_cond_N)(&capsule, cond_n);
            std::fprintf(stderr, "[solver opts] cond_N=%d\n", cond_n);
            std::fflush(stderr);
        }
    }
    auto * config = capsule.nlp_config;
    auto * dims = capsule.nlp_dims;
    auto * in = capsule.nlp_in;
    ocp_nlp_in_get(config, dims, in, 0, "p", w.p.data());
    if (!w.matches_geometry()) {
        throw std::runtime_error(
            "底盘几何不匹配：请用 generator/acados_codegen.py 重新生成 acados C 和 JSON");
    }
    w.p[power_limit] = power_limit_w;
    w.nominal = w.p;
    ocp_nlp_constraints_model_get(config, dims, in, 0, "uh", w.torque_limit.data());
    ocp_nlp_constraints_model_get(config, dims, in, 1, "ubx", w.omega_limit.data());
    // 实机修正（2026-12-25 波形辨识）：
    //  1) 转向轴实测力矩饱和约 1.89 Nm，而生成模型按 5 Nm 规划，默认按 1.8 Nm 收窄 con_h
    //     约束并同步 p[accel_scale]；
    //  2) 转向有效惯量实测约 8.9e-4 kg·m^2（生成模型 0.02 偏大约 22 倍，旧版由 MHE 在线
    //     辨识补偿），摩擦参数同步按实测覆盖。
    // 环境变量 SWERVE_STEER_TORQUE_LIMIT / SWERVE_STEER_INERTIA 可临时覆盖。
    double steer_limit = 1.8;
    if (const char * lim_env = std::getenv("SWERVE_STEER_TORQUE_LIMIT")) {
        const double value = std::atof(lim_env);
        if (value > 0.0) {
            steer_limit = value;
        }
    }
    double steer_inertia = 0.0009;
    if (const char * inertia_env = std::getenv("SWERVE_STEER_INERTIA")) {
        const double value = std::atof(inertia_env);
        if (value > 0.0) {
            steer_inertia = value;
        }
    }
    for (std::size_t i = 0; i < module_count; ++i) {
        const std::size_t j = module_count + i;
        w.torque_limit[j] = steer_limit;
        w.p[inertia + j] = steer_inertia;
        w.p[u_scale + j] = steer_limit / steer_inertia;
        w.p[viscous_b + j] = 0.006;
        w.p[tau_c + j] = 0.13;
        w.p[tau_0 + j] = 0.017;
    }
    w.nominal = w.p;
    JointValues lower{};
    for (std::size_t j = 0; j < joint_count; ++j) {
        lower[j] = -w.torque_limit[j];
    }
    for (int k = 0; k < horizon_steps; ++k) {
        ocp_nlp_constraints_model_set(
            config, dims, in, capsule.nlp_out, k, "lh", lower.data());
        ocp_nlp_constraints_model_set(
            config, dims, in, capsule.nlp_out, k, "uh", w.torque_limit.data());
    }
    std::fprintf(
        stderr, "[solver] steer_torque_limit=%.3f steer_inertia=%.5f\n",
        steer_limit, steer_inertia);
    std::fflush(stderr);
    for (int k = 0; k < horizon_steps; ++k) {
        double dt{};
        ocp_nlp_in_get(config, dims, in, k, "Ts", &dt);
        if (std::abs(dt - prediction_dt) > 1e-12) {
            throw std::runtime_error("预期预测步长为 10 ms");
        }
    }
}

Solver::~Solver() = default;

void Solver::reset()
{
    auto & w = *workspace_;
    w.pending.reset();
    w.p = w.nominal;
    w.use = {};
    w.observer.reset();
    w.measured.fill(0.0);
    w.has_plan = false;
    w.shift_s = 0.0;
    OCP(_acados_reset)(&w.capsule, 1, 0, 0, 0);
}

bool Solver::stage_estimate(
    const swerve_mhe::SwerveVehicleEstimate & e, std::uint64_t generation,
    std::int64_t sampled_ns, std::int64_t now_ns, double timeout_s)
{
    workspace_->pending.reset();
    if (!e.valid || e.generation != generation || e.stamp_ns <= 0 ||
        e.stamp_ns > sampled_ns || sampled_ns > now_ns ||
        !(timeout_s > 0.0 && timeout_s <= 0.2) || (now_ns - e.stamp_ns) * 1e-9 > timeout_s ||
        !e.quality_ok() ||
        !all_finite(e.measured_body_velocity) || !all_finite(e.body_velocity) ||
        !all_finite(e.measured_wheel_omega) || !all_finite(e.wheel_omega) ||
        !all_finite(e.measured_steer_angle) || !all_finite(e.steer_angle) ||
        !all_finite(e.measured_steer_omega) || !all_finite(e.steer_omega)) {
        return false;
    }
    workspace_->pending = e;
    return true;
}

const Solver::EstimateUse & Solver::estimate_use() const
{
    return workspace_->use;
}

bool Solver::compute(
    const Feedback & feedback, const BodyVelocity & target_velocity, double control_dt,
    Solution & solution)
{
    SolverDiagnostics diagnostics;
    return compute(feedback, target_velocity, control_dt, solution, diagnostics);
}

bool Solver::compute(
    const Feedback & feedback, const BodyVelocity & target_velocity, double control_dt,
    Solution & solution, SolverDiagnostics & diagnostics)
{
    solution = {};
    diagnostics = SolverDiagnostics{};
    if (!all_finite(target_velocity) || !std::isfinite(control_dt) || control_dt <= 0.0) {
        reset();
        return false;
    }
    BodyVelocity limited_target = target_velocity;
    for (double & value : limited_target) {
        value = std::clamp(value, -5.0, 5.0);
    }
    auto & w = *workspace_;
    const bool previously_applied = w.use.applied;
    if (previously_applied) {
        w.p = w.nominal;
    }
    w.observer.set_wheel_radius(w.p[radius]);
    if (!w.observer.update(feedback, control_dt, w.measured)) {
        reset();
        return false;
    }
    WheelState corrected;
    w.use = {};
    if (w.pending) {
        if (w.correct(corrected)) {
            w.use.applied = true;
        } else {
            w.use = {};
            w.p = w.nominal;
        }
        w.pending.reset();
    }
    if (previously_applied && !w.use.applied) {
        w.has_plan = false;
        w.shift_s = 0.0;
        OCP(_acados_reset)(&w.capsule, 1, 0, 0, 0);
    }
    WheelState & initial = w.use.applied ? corrected : w.measured;
    w.use.wheel_radius = w.p[radius];
    std::copy_n(initial.begin(), 3, w.use.body_velocity.begin());
    w.shift_s += control_dt;
    int status = ACADOS_UNKNOWN;
    const bool prepared = all_finite(initial) && w.prepare(limited_target, initial);
    if (prepared) {
        status = OCP(_acados_solve)(&w.capsule);
        if (status == ACADOS_SUCCESS && !w.read_solution(initial, solution)) {
            status = ACADOS_UNKNOWN;
        }
    }
    if (status != ACADOS_SUCCESS) {
        // 保留上一份已接受的原始解供下次滚动预测使用，绝不作为本拍输出。
        OCP(_acados_reset)(&w.capsule, 1, 0, 0, 0);
    }
    diagnostics.solver_status = status;
    return status == ACADOS_SUCCESS;
}

bool tracking_effort(
    const Solution & solution, double age_s, const Feedback & feedback,
    const TrackingGains & gains, double power_limit_w, JointValues & effort,
    double max_age_s)
{
    effort = JointValues{};
    if (!(age_s >= 0.0 && age_s <= max_age_s)) {
        return false;
    }

    JointValues candidate{};
    Power power;
    for (std::size_t j = 0; j < joint_count; ++j) {
        const double omega = solution.omega[j] + age_s * solution.accel[j];
        const double omega_error = omega - feedback.omega[j];
        double tau = solution.effort_ff[j];
        if (j < module_count) {
            tau += gains.drive_kd[j] * omega_error;
        } else {
            const auto i = j - module_count;
            // 匀加速度假设下取 x0 与 x1 之间的 Hermite 段。
            const double theta = solution.steer_theta[i] +
                0.5 * age_s * (solution.omega[j] + omega);
            const double theta_error = std::remainder(theta - feedback.steer_theta[i], 2.0 * kPi);
            tau += gains.steer_kp[i] * theta_error + gains.steer_kd[i] * omega_error;
        }
        if (!std::isfinite(tau)) {
            return false;
        }
        candidate[j] = std::clamp(tau, -solution.torque_limit[j], solution.torque_limit[j]);
        power.add(j, candidate[j], feedback.omega[j]);
    }

    if (power.watts() <= power_limit_w) {
        effort = candidate;
        return true;
    }
    const double available = power_limit_w - power.idle;
    if (available < 0.0 || !(power.quadratic > 0.0)) {
        return false;
    }
    const double root = std::sqrt(
        power.linear * power.linear + 4.0 * power.quadratic * available);
    const double scale = power.linear > 0.0 ?
        2.0 * available / (root + power.linear) :
        (root - power.linear) / (2.0 * power.quadratic);
    if (!(scale >= 0.0 && scale <= 1.0 && power.watts(scale) <= power_limit_w + power_tolerance)) {
        return false;
    }
    for (double & tau : candidate) {
        tau *= scale;
    }
    effort = candidate;
    return true;
}

}  // namespace swerve_mpc_solver
