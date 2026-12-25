#include "swerve_vehicle_mhe/swerve_vehicle_mhe.hpp"
#include <pthread.h>
#include <sys/resource.h>
#include <sched.h>
#include "swerve_vehicle_mhe/acados_solver_swerve_vehicle_mhe.h"
#include <acados_c/ocp_nlp_interface.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cstdio>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>

namespace swerve_mhe {
namespace {
// 2026-12-26: 路线B 缩窗 20 -> 8（X5 上 N=20 单次求解 ~104ms 太慢；与生成的 SWERVE_VEHICLE_MHE_N=8 对应，\n// 不一致时下方 static_assert 会编译失败）。
constexpr int horizon_steps = 8, node_count = horizon_steps + 1;
constexpr int NX = 50, NU = 30, NP = 19, NY = 56, NY0 = 106, NYE = 24;
using State = std::array<double, NX>;
using model::mx;
using model::my;
using model::scale;
static_assert(horizon_steps == SWERVE_VEHICLE_MHE_N &&
              node_count == SWERVE_VEHICLE_MHE_N + 1 && NX == SWERVE_VEHICLE_MHE_NX &&
              NU == SWERVE_VEHICLE_MHE_NU && NP == SWERVE_VEHICLE_MHE_NP &&
              NY == SWERVE_VEHICLE_MHE_NY && NY0 == SWERVE_VEHICLE_MHE_NY0 &&
              NYE == SWERVE_VEHICLE_MHE_NYN && SWERVE_VEHICLE_MHE_NBX0 == 35,
    "MHE 窗口、维度与生成模型必须一致");
template<std::size_t N>
bool finite(const std::array<double, N>& a) {
    return std::all_of(a.begin(), a.end(), [](double v) { return std::isfinite(v); });
}
bool valid_sample(const SwerveVehicleMhe::Sample& s) {
    return s.stamp_ns > 0 && std::isfinite(s.dt) && s.dt >= 1e-5 && s.dt <= 1 && finite(s.feedback.drive_omega) &&
           finite(s.feedback.steer_angle) && finite(s.feedback.steer_omega) &&
           std::isfinite(s.feedback.gyro_wz) &&
           (!s.torque_valid || (finite(s.drive_torque) && finite(s.steer_torque))) &&
           (!s.torque_integral_valid ||
            (finite(s.drive_torque_integral) && finite(s.steer_torque_integral))) &&
           (!s.body_velocity_valid || finite(s.body_velocity_measurement)) &&
           (!s.acceleration_valid || finite(s.body_acceleration));
}
void copy4(State& x, int at, const std::array<double, 4>& a) {
    std::copy(a.begin(), a.end(), x.begin() + at);
}
State pack(const SwerveVehicleMhe::Estimate& e) {
    State x{};
    std::copy(e.body_velocity.begin(), e.body_velocity.end(), x.begin());
    copy4(x, 3, e.wheel_omega);
    copy4(x, 7, e.steer_angle);
    copy4(x, 11, e.steer_omega);
    x[15] = e.mass;
    x[16] = e.yaw_inertia;
    x[17] = e.wheel_radius;
    copy4(x, 18, e.drive_inertia);
    copy4(x, 22, e.drive_viscous);
    copy4(x, 26, e.drive_coulomb);
    copy4(x, 30, e.steer_inertia);
    copy4(x, 34, e.steer_viscous);
    copy4(x, 38, e.steer_coulomb);
    copy4(x, 42, e.drive_offset);
    copy4(x, 46, e.steer_offset);
    for (int i = 0; i < 35; ++i)
        x[15 + i] /= scale[i];
    return x;
}
void unpack(const State& x, SwerveVehicleMhe::Estimate& e) {
    State y = x;
    for (int i = 0; i < 35; ++i)
        y[15 + i] *= scale[i];
    std::copy_n(y.begin(), 3, e.body_velocity.begin());
    auto get = [&](int at, std::array<double, 4>& a) { std::copy_n(y.begin() + at, 4, a.begin()); };
    get(3, e.wheel_omega);
    get(7, e.steer_angle);
    get(11, e.steer_omega);
    e.mass = y[15];
    e.yaw_inertia = y[16];
    e.wheel_radius = y[17];
    get(18, e.drive_inertia);
    get(22, e.drive_viscous);
    get(26, e.drive_coulomb);
    get(30, e.steer_inertia);
    get(34, e.steer_viscous);
    get(38, e.steer_coulomb);
    get(42, e.drive_offset);
    get(46, e.steer_offset);
    for (int i = 0; i < 4; ++i) {
        const double lever =
            mx[i] * std::sin(e.steer_angle[i]) - my[i] * std::cos(e.steer_angle[i]);
        // 接触空间反射车体惯量的对角项；非对角轮间耦合仍保留在 MHE 模型中，
        // 该量只用于诊断。
        const double mobility = 1 / e.mass + lever * lever / e.yaw_inertia;
        e.drive_effective_inertia[i] =
            e.drive_inertia[i] + e.wheel_radius * e.wheel_radius / (4 * mobility);
    }
}
}  // namespace

struct SwerveVehicleMhe::Impl {
    Config cfg;
    mutable std::mutex input_mutex, output_mutex;
    std::condition_variable wake;
    std::optional<Sample> pending;
    std::deque<Sample> history;
    std::uint64_t pending_epoch{}, output_epoch{};
    std::optional<Estimate> reset_request;
    Estimate output{}, initial{}, default_initial{};
    std::atomic<bool> running{true};
    std::atomic<bool> solution_valid{false};
    std::atomic<std::uint64_t> epoch{0};
    std::thread worker;
    std::int64_t submitted_stamp{-1};
    std::uint64_t submitted_generation{0}, sequence{0};
    State prior{};
    std::array<State, node_count> trajectory{};
    std::array<double, NY0> y{};
    std::array<double, NY0 * NY0> weights{};
    bool warm{false};
    swerve_vehicle_mhe_solver_capsule* capsule{nullptr};
    ocp_nlp_config* config{nullptr};
    ocp_nlp_dims* dims{nullptr};
    ocp_nlp_in* in{nullptr};
    ocp_nlp_out* out{nullptr};
    std::string error;

    explicit Impl(const Config& c) : cfg(c) {
        // cfg.horizon 表示保留区间数；编译期 OCP 固定为 horizon_steps 个区间、
        // node_count = horizon_steps + 1 个节点，因此把请求窗口裁剪到编译范围。
        cfg.horizon = std::clamp<std::size_t>(cfg.horizon, 2, horizon_steps);
        initial.mass = cfg.mass;
        initial.yaw_inertia = cfg.yaw_inertia;
        initial.wheel_radius = cfg.wheel_radius;
        initial.drive_inertia = cfg.motor_prior.drive_eff_inertia;
        initial.steer_inertia = cfg.motor_prior.steer_eff_inertia;
        initial.drive_viscous = cfg.motor_prior.drive_b;
        initial.drive_coulomb = cfg.motor_prior.drive_tau_c;
        initial.steer_viscous = cfg.motor_prior.steer_b;
        initial.steer_coulomb = cfg.motor_prior.steer_tau_c;
        initial.drive_offset = cfg.motor_prior.drive_tau_0;
        initial.steer_offset = cfg.motor_prior.steer_tau_0;
        prior = pack(initial);
        output = initial;
        default_initial = initial;
        if (!finite(prior) || cfg.mass <= 0 || cfg.yaw_inertia <= 0 || cfg.wheel_radius <= 0 ||
            !std::isfinite(cfg.max_gap_s) || cfg.max_gap_s <= 0 ||
            !std::isfinite(cfg.wheel_deadband) || !std::isfinite(cfg.steer_deadband) ||
            cfg.wheel_deadband <= 0 || cfg.steer_deadband <= 0 ||
            !std::isfinite(cfg.tire_longitudinal_stiffness) ||
            cfg.tire_longitudinal_stiffness <= 0 || !std::isfinite(cfg.tire_lateral_stiffness) ||
            cfg.tire_lateral_stiffness <= 0) {
            error = "车辆 MHE 先验/配置无效";
            running = false;
            return;
        }
        for (int i = 0; i < 4; ++i) {
            if (initial.drive_inertia[i] <= 0 || initial.steer_inertia[i] <= 0 ||
                initial.drive_viscous[i] < 0 || initial.steer_viscous[i] < 0 ||
                initial.drive_coulomb[i] < 0 || initial.steer_coulomb[i] < 0) {
                error = "电机参数先验无效";
                running = false;
                return;
            }
        }
        if (cfg.mass < cfg.min_mass || cfg.mass > cfg.max_mass ||
            cfg.yaw_inertia < cfg.min_yaw_inertia || cfg.yaw_inertia > cfg.max_yaw_inertia ||
            cfg.wheel_radius < cfg.min_wheel_radius || cfg.wheel_radius > cfg.max_wheel_radius) {
            error = "车辆参数先验超出边界";
            running = false;
            return;
        }
        if (!valid_prior(initial) || !std::isfinite(cfg.min_mass) || !std::isfinite(cfg.max_mass) ||
            !std::isfinite(cfg.min_yaw_inertia) || !std::isfinite(cfg.max_yaw_inertia) ||
            !std::isfinite(cfg.min_wheel_radius) || !std::isfinite(cfg.max_wheel_radius) ||
            cfg.min_mass <= 0 || cfg.min_yaw_inertia <= 0 || cfg.min_wheel_radius <= 0) {
            error = "物理 MHE 先验/边界无效";
            running = false;
            return;
        }
        capsule = swerve_vehicle_mhe_acados_create_capsule();
        if (!capsule || swerve_vehicle_mhe_acados_create(capsule)) {
            error = "车辆 MHE acados 初始化失败";
            running = false;
            return;
        }
        config = swerve_vehicle_mhe_acados_get_nlp_config(capsule);
        dims = swerve_vehicle_mhe_acados_get_nlp_dims(capsule);
        in = swerve_vehicle_mhe_acados_get_nlp_in(capsule);
        out = swerve_vehicle_mhe_acados_get_nlp_out(capsule);
        try {
            worker = std::thread(&Impl::run, this);
        } catch (const std::exception & e) {
            running = false;
            error = e.what();
        }
    }
    void run() {
        sched_param scheduling{};
        // 完整 SQP 求解不得继承控制器的实时优先级。
        if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &scheduling) != 0 ||
            setpriority(PRIO_PROCESS, 0, std::max(10, getpriority(PRIO_PROCESS, 0))) != 0) {
            std::lock_guard<std::mutex> lock(output_mutex);
            output.solver_status = -101;
            running = false;
            return;
        }
        loop();
    }
    bool valid_prior(const Estimate& e) const {
        const auto within = [](double v, double lo, double hi) {
            return std::isfinite(v) && v >= lo && v <= hi;
        };
        bool ok = finite(pack(e)) && within(e.mass, cfg.min_mass, cfg.max_mass) &&
            within(e.yaw_inertia, cfg.min_yaw_inertia, cfg.max_yaw_inertia) &&
            within(e.wheel_radius, cfg.min_wheel_radius, cfg.max_wheel_radius);
        for (int i = 0; i < 4; ++i)
            ok = ok && within(e.drive_inertia[i], 1e-5, 1) && within(e.steer_inertia[i], 1e-5, 1) &&
                within(e.drive_viscous[i], 0, 2) && within(e.steer_viscous[i], 0, 2) &&
                within(e.drive_coulomb[i], 0, 5) && within(e.steer_coulomb[i], 0, 5) &&
                within(e.drive_offset[i], -5, 5) && within(e.steer_offset[i], -5, 5);
        if (!ok) {
            static int dbg_n = 0;
            if (dbg_n++ < 3) {
                std::fprintf(stderr, "[MV] ok=0 finite=%d mass=%.17g yaw=%.17g r=%.17g bounds m[%g,%g] y[%g,%g] r[%g,%g]\n",
                    int(finite(pack(e))), e.mass, e.yaw_inertia, e.wheel_radius,
                    cfg.min_mass, cfg.max_mass, cfg.min_yaw_inertia, cfg.max_yaw_inertia,
                    cfg.min_wheel_radius, cfg.max_wheel_radius);
                for (int i = 0; i < 4; ++i)
                    std::fprintf(stderr, "[MV] i=%d dJ=%.17g sJ=%.17g dB=%.17g sB=%.17g dC=%.17g sC=%.17g dO=%.17g sO=%.17g\n",
                        i, e.drive_inertia[i], e.steer_inertia[i], e.drive_viscous[i], e.steer_viscous[i],
                        e.drive_coulomb[i], e.steer_coulomb[i], e.drive_offset[i], e.steer_offset[i]);
            }
        }
        return ok;
    }
    ~Impl() {
        stop();
        if (capsule) {
            if (config)
                swerve_vehicle_mhe_acados_free(capsule);
            swerve_vehicle_mhe_acados_free_capsule(capsule);
        }
    }
    void stop() {
        running = false;
        wake.notify_all();
        if (worker.joinable())
            worker.join();
        solution_valid = false;
        std::lock_guard<std::mutex> lock(output_mutex);
        output.valid = false;
    }
    void reset(const Estimate& e) {
        std::lock_guard<std::mutex> lock(input_mutex);
        ++epoch;
        solution_valid = false;
        pending.reset();
        submitted_stamp = -1;
        submitted_generation = 0;
        reset_request = e;
        {
            std::lock_guard<std::mutex> result_lock(output_mutex);
            output = {};
        }
        wake.notify_one();
    }
    bool submit(const Sample& s) {
        if (!running || !valid_sample(s))
            return false;
        std::unique_lock<std::mutex> lock(input_mutex, std::try_to_lock);
        if (!lock.owns_lock())
            return false;
        if (pending_epoch == epoch && s.generation == submitted_generation &&
            s.stamp_ns <= submitted_stamp)
            return false;
        submitted_stamp = s.stamp_ns;
        submitted_generation = s.generation;
        pending_epoch = epoch.load();
        pending = s;
        lock.unlock();
        wake.notify_one();
        return true;
    }
    State measured(const Sample& s) const {
        State x = prior;
        copy4(x, 3, s.feedback.drive_omega);
        copy4(x, 7, s.feedback.steer_angle);
        copy4(x, 11, s.feedback.steer_omega);
        x[0] = x[1] = 0;
        x[2] = s.feedback.gyro_wz;
        for (int i = 0; i < 4; ++i) {
            const double v = s.feedback.drive_omega[i] * prior[17] * scale[2];
            x[0] += .25 * (v * std::cos(x[7 + i]) + my[i] * x[2]);
            x[1] += .25 * (v * std::sin(x[7 + i]) - mx[i] * x[2]);
        }
        if (s.body_velocity_valid)
            std::copy(s.body_velocity_measurement.begin(), s.body_velocity_measurement.end(),
                      x.begin());
        return x;
    }
    std::array<bool, 35> identifiable() const {
        std::array<bool, 35> mask{};
        if (history.size() < cfg.horizon + 1)
            return mask;
        bool inputs = true;
        bool independent = history.back().body_velocity_valid || history.back().acceleration_valid;
        double transl_excitation = 0, yaw_excitation = 0;
        for (std::size_t k = 1; k < history.size(); ++k) {
            const auto& s = history[k];
            const auto& prev = history[k - 1];
            // 终端节点没有配点区间，因此使用前一个样本的加速度观测。
            independent &= s.body_velocity_valid || prev.acceleration_valid;
            inputs &= s.torque_valid;
            const double dt = s.dt;
            transl_excitation +=
                std::pow(s.feedback.drive_omega[0] - prev.feedback.drive_omega[0], 2);
            yaw_excitation += std::pow((s.feedback.gyro_wz - prev.feedback.gyro_wz) / dt, 2);
        }
        if (!inputs)
            return mask;
        // 速度/加速度参考可打破轮半径与轮速的尺度歧义；纯直线窗口无法唯一
        // 分离车体惯量与转子惯量，因此未发生转向时保留先验值。
        mask[2] = independent && transl_excitation > .01;
        mask[0] = mask[1] = independent && transl_excitation > .01 && yaw_excitation > .1;
        for (int axis = 0; axis < 8; ++axis) {
            Eigen::Matrix4d information = Eigen::Matrix4d::Zero();
            const int i = axis % 4;
            const bool steer = axis >= 4;
            for (std::size_t k = 1; k < history.size(); ++k) {
                const auto& s = history[k];
                const auto& prev = history[k - 1];
                double w = steer ? s.feedback.steer_omega[i] : s.feedback.drive_omega[i];
                double wp = steer ? prev.feedback.steer_omega[i] : prev.feedback.drive_omega[i];
                Eigen::Vector4d phi(
                    (w - wp) / s.dt * .02, w * .02,
                    std::tanh(w / (steer ? cfg.steer_deadband : cfg.wheel_deadband)) * .1, .1);
                information.noalias() += phi * phi.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(information);
            const bool excited = eig.info() == Eigen::Success && eig.eigenvalues()[0] > 1e-5;
            // 驱动接触载荷会混淆转子惯量与摩擦，因此只在独立观测到车体
            // 运动时才自适应这些物理参数。
            const bool active = excited && (steer || (independent && yaw_excitation > .1));
            for (int index : {steer ? 15 + i : 3 + i, steer ? 19 + i : 7 + i,
                              steer ? 23 + i : 11 + i, steer ? 31 + i : 27 + i})
                mask[index] = active;
        }
        return mask;
    }
    void set_bounds(int stage, const std::array<bool, 35>& mask) {
        if (stage > 0)
            return;  // 转向角恒定时，根节点边界可精确传播
        std::array<double, 35> lo{}, hi{};
        for (int i = 0; i < 35; ++i) {
            double lower = 0, upper = 5;
            if (i == 0) {
                lower = cfg.min_mass;
                upper = cfg.max_mass;
            } else if (i == 1) {
                lower = cfg.min_yaw_inertia;
                upper = cfg.max_yaw_inertia;
            } else if (i == 2) {
                lower = cfg.min_wheel_radius;
                upper = cfg.max_wheel_radius;
            } else if ((i >= 3 && i < 7) || (i >= 15 && i < 19)) {
                lower = 1e-5;
                upper = 1;
            } else if ((i >= 7 && i < 11) || (i >= 19 && i < 23))
                upper = 2;
            else if (i >= 27)
                lower = -5;
            lo[i] = (mask[i] || stage > 0) ? lower / scale[i] : prior[15 + i];
            hi[i] = (mask[i] || stage > 0) ? upper / scale[i] : prior[15 + i];
        }
        ocp_nlp_constraints_model_set(config, dims, in, out, stage, "lbx", lo.data());
        ocp_nlp_constraints_model_set(config, dims, in, out, stage, "ubx", hi.data());
    }
    void stage_data(int k, const Sample& s, const Sample& next, const State& guess,
                    const std::array<bool, 35>& mask, bool terminal) {
        const int dim = terminal ? NYE : (k == 0 ? NY0 : NY);
        std::fill_n(y.begin(), dim, 0.0);
        std::fill_n(weights.begin(), dim * dim, 0.0);
        auto weight = [&](int i, double value) { weights[i * dim + i] = value; };
        for (int i = 0; i < 4; ++i) {
            y[i] = s.feedback.drive_omega[i];
            weight(i, 400);
            y[4 + i] = s.feedback.steer_angle[i];
            weight(4 + i, 40000);
            y[8 + i] = s.feedback.steer_omega[i];
            weight(8 + i, 400);
        }
        y[12] = s.feedback.gyro_wz;
        weight(12, 40000);
        for (int i = 13; i < 21; ++i)
            weight(i, 100);  // 软不滑动残差权重，单位：m/s
        for (int i = 0; i < 3; ++i) {
            y[21 + i] = s.body_velocity_valid ? s.body_velocity_measurement[i] : 0;
            weight(21 + i, s.body_velocity_valid ? 400 : 0);
        }
        std::array<double, NP> p{};
        if (next.torque_valid) {
            std::copy(next.drive_torque.begin(), next.drive_torque.end(), p.begin());
            std::copy(next.steer_torque.begin(), next.steer_torque.end(), p.begin() + 4);
        }
        p[8] = next.dt;
        for (int i = 0; i < 4; ++i) {
            p[9 + i] = cfg.wheel_deadband;
            p[13 + i] = cfg.steer_deadband;
        }
        p[17] = cfg.tire_longitudinal_stiffness;
        p[18] = cfg.tire_lateral_stiffness;
        swerve_vehicle_mhe_acados_update_params(capsule, k, p.data(), NP);
        if (!terminal) {
            for (int i = 0; i < 2; ++i) {
                y[24 + i] = s.acceleration_valid ? s.body_acceleration[i] : 0;
                weight(24 + i, s.acceleration_valid ? 25 : 0);
            }
            for (int i = 0; i < 7; ++i) {
                const double sigma = i < 3 ? .5 : 5;
                weight(26 + i, .75 * (next.torque_valid ? 1. : 1e-6) / (sigma * sigma));
                weight(33 + i, .25 * (next.torque_valid ? 1. : 1e-6) / (sigma * sigma));
            }
            for (int i = 0; i < 8; ++i) {
                const double sigma = i < 4 ? .03 : 1;
                weight(40 + i, (next.torque_valid ? 1. : 1e-6) / (sigma * sigma));
            }
            for (int i = 48; i < 56; ++i)
                weight(i, 1. / 25);
            if (k == 0)
                for (int i = 0; i < NX; ++i) {
                    y[NY + i] = prior[i];
                    weight(NY + i, i < 15 ? (i >= 7 && i < 11 ? 100 : 1) : 4);
                }
            std::array<double, NU> u{};
            if (warm)
                ocp_nlp_out_get(config, dims, out, std::min(k + 1, horizon_steps - 1), "u", u.data());
            ocp_nlp_out_set(config, dims, out, in, k, "u", u.data());
        }
        // 零时长补齐表示没有经过时间也没有额外观测；窗口填满前只保留
        // 根节点到达先验。
        if (!terminal && next.dt == 0)
            for (int i = 0; i < NY; ++i)
                weight(i, 0);
        ocp_nlp_cost_model_set(config, dims, in, k, "yref", y.data());
        ocp_nlp_cost_model_set(config, dims, in, k, "W", weights.data());
        ocp_nlp_out_set(config, dims, out, in, k, "x", const_cast<double*>(guess.data()));
        set_bounds(k, mask);
    }
    Estimate solve(const Sample& sample) {
        const auto begin = std::chrono::steady_clock::now();
        Estimate result = initial;
        result.generation = sample.generation;
        result.stamp_ns = sample.stamp_ns;
        result.measured_wheel_omega = sample.feedback.drive_omega;
        result.measured_steer_angle = sample.feedback.steer_angle;
        result.measured_steer_omega = sample.feedback.steer_omega;
        Sample raw_sample = sample;
        raw_sample.body_velocity_valid = false;
        const State raw = measured(raw_sample);
        std::copy_n(raw.begin(), 3, result.measured_body_velocity.begin());
        result.sequence = ++sequence;
        result.samples = std::min(history.size(), cfg.horizon);
        const int n = horizon_steps, missing = node_count - static_cast<int>(history.size());
        auto mask = identifiable();
        result.parameter_identifiable = mask;
        const auto node = [&](int k) -> const Sample & {
            return history[static_cast<std::size_t>(std::max(0, k - missing))];
        };
        for (int k = 0; k <= n; ++k) {
            Sample next = node(std::min(k + 1, n));
            if (k < missing) {
                next.dt = 0;
                next.torque_valid = false;
            }
            State guess = measured(node(k));
            if (warm && missing == 0)
                guess = trajectory[std::min(k + 1, n)];
            for (int j = 15; j < NX; ++j)
                guess[j] = prior[j];
            stage_data(k, node(k), next, guess, mask, k == n);
        }
        const int status = swerve_vehicle_mhe_acados_solve(capsule);
        result.solver_status = status;
        auto* solver = swerve_vehicle_mhe_acados_get_nlp_solver(capsule);
        ocp_nlp_get(solver, "res_stat", &result.residual_stationarity);
        ocp_nlp_get(solver, "res_eq", &result.residual_dynamics);
        ocp_nlp_get(solver, "nlp_iter", &result.iterations);
        ocp_nlp_get(solver, "res_ineq", &result.residual_inequality);
        ocp_nlp_get(solver, "res_comp", &result.residual_complementarity);
        State terminal{};
        ocp_nlp_out_get(config, dims, out, n, "x", terminal.data());
        if (status == 0 && finite(terminal)) {
            // 发布物理参数前恢复精确的冻结先验，并投影掉浮点边界容差
            // （例如 -1e-11 N·m 摩擦）。
            for (int j = 0; j < 35; ++j) {
                if (!mask[j])
                    terminal[15 + j] = prior[15 + j];
                else if (j < 27)
                    terminal[15 + j] = std::max(0., terminal[15 + j]);
            }
            unpack(terminal, result);
            double squared = 0;
            for (int i = 0; i < 4; ++i) {
                squared += std::pow(result.wheel_omega[i] - sample.feedback.drive_omega[i], 2);
                squared += std::pow(result.steer_angle[i] - sample.feedback.steer_angle[i], 2);
                squared += std::pow(result.steer_omega[i] - sample.feedback.steer_omega[i], 2);
            }
            result.measurement_rms = std::sqrt(squared / 12);
            result.valid = result.quality_ok() && valid_prior(result);
            {
                static int vn = 0;
                const int k = vn++;
                int nmask = 0;
                for (bool b : mask) nmask += int(b);
                if (k % 100 == 0 || (!result.valid && k < 600)) {
                    std::fprintf(stderr,
                        "[MV3] k=%d qok=%d vp=%d valid=%d hist=%zu ep=%llu warm=%d nmask=%d status=%d it=%d rms=%.4f res=[%.2e %.2e %.2e %.2e] mass=%.3f\n",
                        k, int(result.quality_ok()), int(valid_prior(result)), int(result.valid),
                        history.size(), (unsigned long long)epoch.load(), int(warm), nmask,
                        result.solver_status, result.iterations, result.measurement_rms,
                        result.residual_stationarity, result.residual_dynamics,
                        result.residual_inequality, result.residual_complementarity, result.mass);
                }
            }
            if (result.valid) {
                for (int k = 0; k <= n; ++k)
                    ocp_nlp_out_get(config, dims, out, k, "x", trajectory[k].data());
                if (history.size() == cfg.horizon + 1)
                    prior = trajectory[missing + 1];
                // 估计出的常值参数作为下一次到达先验；到达状态只推进到
                // 下一条保留的最旧测量。
                for (int j = 15; j < NX; ++j)
                    prior[j] = terminal[j];
                warm = true;
            }
        }
        if (!result.valid) {
            // 从本次测量重新起窗，绝不沿用失败的迭代结果。
            warm = false;
            history.clear();
            history.push_back(sample);
            prior = pack(initial);
            prior = measured(sample);
            swerve_vehicle_mhe_acados_reset(capsule, 1, 1, 0, 1);
        }
        result.solve_time_us =
            std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin)
                .count();
        return result;
    }
    void loop() noexcept {
        std::uint64_t active_epoch = 0;
        try {
            while (running) {
                std::optional<Sample> next;
                std::optional<Estimate> reset;
                std::uint64_t ticket;
                {
                    std::unique_lock<std::mutex> lock(input_mutex);
                    wake.wait_for(lock, std::chrono::milliseconds(10), [&] {
                        return !running || active_epoch != epoch || pending.has_value();
                    });
                    if (!running)
                        return;
                    ticket = epoch.load();
                    reset.swap(reset_request);
                    if (pending_epoch == ticket)
                        next.swap(pending);
                    else
                        pending.reset();
                }
                if (ticket != active_epoch) {
                    history.clear();
                    warm = false;
                    sequence = 0;
                    initial = reset.value_or(default_initial);
                    initial.valid = false;
                    prior = pack(initial);
                    swerve_vehicle_mhe_acados_reset(capsule, 1, 1, 0, 1);
                    active_epoch = ticket;
                }
                if (!next)
                    continue;
                Sample sample = *next;
                if (!history.empty()) {
                    const auto& prev = history.back();
                    if (sample.stamp_ns > 0 && prev.stamp_ns > 0)
                        sample.dt = (sample.stamp_ns - prev.stamp_ns) * 1e-9;
                    if (sample.generation == prev.generation && sample.dt > 0 && sample.dt < 1e-5)
                        continue;
                    if (sample.torque_integral_valid) {
                        if (prev.torque_integral_valid &&
                            sample.torque_integral_epoch == prev.torque_integral_epoch &&
                            sample.dt > 0) {
                            for (int i = 0; i < 4; ++i) {
                                sample.drive_torque[i] = (sample.drive_torque_integral[i] -
                                                          prev.drive_torque_integral[i]) /
                                                         sample.dt;
                                sample.steer_torque[i] = (sample.steer_torque_integral[i] -
                                                          prev.steer_torque_integral[i]) /
                                                         sample.dt;
                            }
                        } else
                            sample.torque_valid = false;
                    }
                    if (sample.generation != prev.generation || sample.dt > cfg.max_gap_s ||
                        sample.dt <= 0) {
                        static int rc = 0;
                        if (rc++ < 16 || rc % 500 == 0)
                            std::fprintf(stderr, "[RST] n=%d gen=%llu/%llu dt=%.6f hist=%zu warm=%d\n",
                                rc, (unsigned long long)sample.generation,
                                (unsigned long long)prev.generation, sample.dt, history.size(), int(warm));
                        history.clear();
                        solution_valid = false;
                        warm = false;
                        {
                            std::lock_guard<std::mutex> result_lock(output_mutex);
                            if (ticket == epoch)
                                output.valid = false;
                        }
                        prior = pack(initial);
                        swerve_vehicle_mhe_acados_reset(capsule, 1, 1, 0, 1);
                    }
                }
                if (!history.empty())
                    for (int i = 0; i < 4; ++i) {
                        double& q = sample.feedback.steer_angle[i];
                        q += std::round((history.back().feedback.steer_angle[i] - q) / (2 * M_PI)) *
                             2 * M_PI;
                    }
                if (history.empty())
                    prior = measured(sample);
                history.push_back(sample);
                while (history.size() > cfg.horizon + 1)
                    history.pop_front();
                if (history.size() < 2)
                    continue;
                auto result = solve(sample);
                {
                    std::lock_guard<std::mutex> lock(output_mutex);
                    if (ticket == epoch) {
                        output_epoch = ticket;
                        output = result;
                        solution_valid = result.valid;
                    } else {
                        static int sc = 0;
                        if (sc++ < 8 || sc % 500 == 0)
                            std::fprintf(stderr, "[SAVE] skipped ticket=%llu epoch=%llu valid=%d\n",
                                (unsigned long long)ticket, (unsigned long long)epoch.load(), int(result.valid));
                    }
                }
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(output_mutex);
            output.valid = false;
            output_epoch = epoch.load();
            solution_valid = false;
            output.solver_status = -100;
            running = false;
        }
    }
};
void SwerveVehicleMhe::InputAccumulator::append(Sample& sample, double max_gap_s) {
    const bool valid =
        sample.torque_valid && finite(sample.drive_torque) && finite(sample.steer_torque);
    const double dt = (sample.stamp_ns - previous_stamp) * 1e-9;
    if (!valid || !previous_valid || sample.generation != previous_generation ||
        previous_stamp <= 0 || dt <= 0 || dt > max_gap_s) {
        ++epoch;
        drive_integral.fill(0);
        steer_integral.fill(0);
    } else
        for (int i = 0; i < 4; ++i) {
            drive_integral[i] += .5 * dt * (previous_drive[i] + sample.drive_torque[i]);
            steer_integral[i] += .5 * dt * (previous_steer[i] + sample.steer_torque[i]);
        }
    sample.drive_torque_integral = drive_integral;
    sample.steer_torque_integral = steer_integral;
    sample.torque_integral_epoch = epoch;
    sample.torque_integral_valid = valid;
    previous_drive = sample.drive_torque;
    previous_steer = sample.steer_torque;
    previous_stamp = sample.stamp_ns;
    previous_generation = sample.generation;
    previous_valid = valid;
}
SwerveVehicleMhe::SwerveVehicleMhe() : SwerveVehicleMhe(Config{}) {}
SwerveVehicleMhe::SwerveVehicleMhe(const Config& c) : impl_(std::make_unique<Impl>(c)) {
    error_ = impl_->error;
}
SwerveVehicleMhe::~SwerveVehicleMhe() = default;
void SwerveVehicleMhe::invalidate() noexcept {
    ++impl_->epoch;
    impl_->solution_valid = false;
    impl_->wake.notify_one();
}
void SwerveVehicleMhe::stop() {
    impl_->stop();
}
void SwerveVehicleMhe::reset() {
    impl_->reset(impl_->default_initial);
}
void SwerveVehicleMhe::reset(const Estimate& e) {
    if (impl_->valid_prior(e))
        impl_->reset(e);
    else
        impl_->reset(impl_->default_initial);
}
bool SwerveVehicleMhe::submit(const Sample& s) {
    return impl_->submit(s);
}
bool SwerveVehicleMhe::try_get(Estimate& e) const {
    std::unique_lock<std::mutex> lock(impl_->output_mutex, std::try_to_lock);
    if (!lock.owns_lock() || (impl_->running && impl_->output_epoch != impl_->epoch))
        return false;
    e = impl_->output;
    return impl_->running && e.valid;
}
bool SwerveVehicleMhe::has_valid_solution() const noexcept {
    return impl_->running && impl_->solution_valid;
}
SwerveVehicleMhe::Estimate SwerveVehicleMhe::latest() const {
    std::lock_guard<std::mutex> lock(impl_->output_mutex);
    return impl_->output_epoch == impl_->epoch ? impl_->output : Estimate{};
}
std::size_t SwerveVehicleMhe::pending_samples() const {
    std::lock_guard<std::mutex> lock(impl_->input_mutex);
    return impl_->pending.has_value() ? 1u : 0u;
}
}  // namespace swerve_mhe
