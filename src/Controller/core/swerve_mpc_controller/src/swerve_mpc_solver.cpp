#include "swerve_mpc_controller/swerve_mpc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include SWERVE_SOLVER_HEADER

namespace engibot_controller::swerve_mpc
{
namespace
{

// acados v0.6.0 prefixes exported functions and dimension macros with the OCP name.
#define JOIN_IMPL(a, b) a##b
#define JOIN(a, b) JOIN_IMPL(a, b)
#define OCP(suffix) JOIN(SWERVE_SOLVER_NAME, suffix)
#define DIM(suffix) JOIN(SWERVE_SOLVER_PREFIX, suffix)

static_assert(DIM(_NX) == 15 && DIM(_NU) == joint_count && DIM(_NP) == 47);
static_assert(DIM(_NY0) == 20 && DIM(_NY) == 20 && DIM(_NYN) == 11);
static_assert(DIM(_NBX0) == 15 && DIM(_NBX) == joint_count && DIM(_NH0) == joint_count);
constexpr int horizon_steps = DIM(_N);
static_assert(horizon_steps == 12);

using State = std::array<double, DIM(_NX)>;
using StageParameters = std::array<double, DIM(_NP)>;
using StageReference = std::array<double, DIM(_NY)>;
using Plan = std::array<JointValues, horizon_steps>;

// State and parameter block offsets follow model/params.py.
constexpr int drive_omega = 3;
constexpr int steer_theta = 7;
constexpr int steer_omega = 11;
constexpr int inertia = 0;
constexpr int target_v = 8;
constexpr int tau_0 = 11;
constexpr int viscous_b = 19;
constexpr int tau_c = 27;
constexpr int coulomb_scale = 35;
constexpr int power_limit = 37;
constexpr int u_scale = 38;
constexpr int radius = 46;
constexpr double pi = 3.14159265358979323846;
constexpr double drive_omega_lpf_tau = 0.005;
constexpr double drive_power_limit = 47.0;  // compiled into the discrete model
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

double nearest_steer_theta(double angle, double anchor)
{
    const double delta = std::remainder(angle - anchor, pi);
    if (std::abs(std::abs(delta) - 0.5 * pi) > 0.10) {
        return anchor + delta;
    }
    const double positive = anchor + 0.5 * pi;
    const double negative = anchor - 0.5 * pi;
    const double difference = std::abs(positive) - std::abs(negative);
    if (std::abs(difference) <= 1e-12) {
        return angle >= anchor ? positive : negative;
    }
    return difference < 0.0 ? positive : negative;
}

// R2 steering pivots in FL, RL, RR, FR order. Match the fixed Jacobian in params.py.
constexpr double hx = 0.180;
constexpr double hy = 0.185;
constexpr ModuleValues module_x{hx, -hx, -hx, hx};
constexpr ModuleValues module_y{hy, hy, -hy, -hy};

StageReference make_reference(
    const BodyVelocity & target_velocity, const State & measured,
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

// P(scale) = quadratic * scale^2 + linear * scale + idle, in watts.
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
    JointValues torque_limit{};
    JointValues omega_limit{};
    State measured{};
    bool initialized{false};
    Plan accepted_plan{};
    bool has_plan{false};
    double shift_s{};

    ~Workspace()
    {
        OCP(_acados_free)(&capsule);
    }

    void measure(const Feedback & feedback, double control_dt)
    {
        const double alpha = initialized ? control_dt / (drive_omega_lpf_tau + control_dt) : 1.0;
        measured[0] = 0.0;
        measured[1] = 0.0;
        measured[2] = feedback.gyro_wz;
        for (std::size_t i = 0; i < module_count; ++i) {
            double & omega = measured[drive_omega + i];
            double & theta = measured[steer_theta + i];
            omega += alpha * (feedback.omega[i] - omega);
            theta = initialized ?
                theta + std::remainder(feedback.steer_theta[i] - theta, 2.0 * pi) :
                feedback.steer_theta[i];
            measured[steer_omega + i] = feedback.omega[module_count + i];
            // Symmetric module coordinates have zero mean in both directions.
            measured[0] += p[radius] * omega * std::cos(theta) / module_count;
            measured[1] += p[radius] * omega * std::sin(theta) / module_count;
        }
        initialized = true;
    }

    JointValues nominal_accel(int stage, const State & x, const StageReference & y_ref) const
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

    JointValues normalized_control(const State & x, const JointValues & accel) const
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

    bool predict(int stage, State & x, JointValues & u_normalized, State & next)
    {
        // acados binds the stage parameters and workspace to the generated discrete model.
        auto & dynamics = capsule.discr_dyn_phi_fun[stage];
        ext_fun_arg_t input_types[]{COLMAJ, COLMAJ, IGNORE_ARGUMENT};
        ext_fun_arg_t output_types[]{COLMAJ};
        void * inputs[]{x.data(), u_normalized.data(), nullptr};
        void * outputs[]{next.data()};
        dynamics.evaluate(&dynamics, input_types, inputs, output_types, outputs);
        return all_finite(next);
    }

    // A stale acados model has the same dimensions. Probe its actual yaw row once
    // at construction, with each wheel pointing along X and then Y.
    bool matches_geometry()
    {
        if (p[radius] != 0.065) {
            return false;
        }
        constexpr double sum_r2 = module_count * (hx * hx + hy * hy);
        for (std::size_t i = 0; i < module_count; ++i) {
            for (const bool lateral : {false, true}) {
                State x{}, next{};
                JointValues u{};
                x[steer_theta + i] = lateral ? 0.5 * pi : 0.0;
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

    bool prepare(const BodyVelocity & target_velocity)
    {
        auto * config = capsule.nlp_config;
        auto * dims = capsule.nlp_dims;
        auto * in = capsule.nlp_in;
        auto * out = capsule.nlp_out;
        std::copy(target_velocity.begin(), target_velocity.end(), p.begin() + target_v);
        auto y_ref = make_reference(target_velocity, measured, omega_limit, p[radius]);
        if (ocp_nlp_constraints_model_set(config, dims, in, out, 0, "lbx", measured.data()) ||
            ocp_nlp_constraints_model_set(config, dims, in, out, 0, "ubx", measured.data())) {
            return false;
        }

        State x = measured;
        for (int k = 0; k <= horizon_steps; ++k) {
            // The terminal cost consumes only the first 11 entries of y_ref.
            if (OCP(_acados_update_params)(&capsule, k, p.data(), p.size()) ||
                ocp_nlp_cost_model_set(config, dims, in, k, "yref", y_ref.data())) {
                return false;
            }
            ocp_nlp_out_set(config, dims, out, in, k, "x", x.data());
            if (k < horizon_steps) {
                auto u_normalized = normalized_control(x, nominal_accel(k, x, y_ref));
                ocp_nlp_out_set(config, dims, out, in, k, "u", u_normalized.data());
                State next{};
                if (!predict(k, x, u_normalized, next)) {
                    return false;
                }
                x = next;
            }
        }
        return true;
    }

    bool read_solution(Solution & solution)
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

        State next{};
        auto u_normalized = normalized_control(measured, plan[0]);
        if (!predict(0, measured, u_normalized, next)) {
            return false;
        }
        Solution candidate{};
        candidate.torque_limit = torque_limit;
        std::copy_n(measured.begin() + steer_theta, module_count, candidate.steer_theta.begin());
        Power power;
        for (std::size_t j = 0; j < joint_count; ++j) {
            const auto index = omega_index(j);
            candidate.omega[j] = measured[index];
            candidate.accel[j] = (next[index] - measured[index]) / prediction_dt;
            candidate.effort_ff[j] = p[inertia + j] * candidate.accel[j] + friction(p, j, measured[index]);
            power.add(j, candidate.effort_ff[j], measured[index]);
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
{
    if (!std::isfinite(power_limit_w) || power_limit_w <= 0.0) {
        throw std::invalid_argument("power_limit_w must be finite and positive");
    }
    workspace_ = std::make_unique<Workspace>();
    auto & w = *workspace_;
    auto & capsule = w.capsule;
    if (OCP(_acados_create)(&capsule) != ACADOS_SUCCESS) {
        throw std::runtime_error("Failed to create swerve acados solver");
    }
    auto * config = capsule.nlp_config;
    auto * dims = capsule.nlp_dims;
    auto * in = capsule.nlp_in;
    ocp_nlp_in_get(config, dims, in, 0, "p", w.p.data());
    if (!w.matches_geometry()) {
        throw std::runtime_error(
            "Swerve geometry mismatch: regenerate acados C and JSON with model/acados_codegen.py");
    }
    w.p[power_limit] = power_limit_w;
    ocp_nlp_constraints_model_get(config, dims, in, 0, "uh", w.torque_limit.data());
    ocp_nlp_constraints_model_get(config, dims, in, 1, "ubx", w.omega_limit.data());
    for (int k = 0; k < horizon_steps; ++k) {
        double dt{};
        ocp_nlp_in_get(config, dims, in, k, "Ts", &dt);
        if (std::abs(dt - prediction_dt) > 1e-12) {
            throw std::runtime_error("Expected a 10 ms prediction step");
        }
    }
}

Solver::~Solver() = default;

void Solver::reset()
{
    auto & w = *workspace_;
    w.initialized = false;
    w.has_plan = false;
    w.shift_s = 0.0;
    w.measured.fill(0.0);
    OCP(_acados_reset)(&w.capsule, 1, 0, 0, 0);
}

int Solver::solve(const Feedback & feedback, BodyVelocity target_velocity, double control_dt,
                  Solution & solution)
{
    solution = {};
    if (!all_finite(feedback.omega) || !all_finite(feedback.steer_theta) ||
        !std::isfinite(feedback.gyro_wz) || !all_finite(target_velocity) ||
        !std::isfinite(control_dt) || control_dt <= 0.0) {
        reset();
        return ACADOS_UNKNOWN;
    }
    for (double & value : target_velocity) {
        value = std::clamp(value, -5.0, 5.0);
    }
    auto & w = *workspace_;
    w.measure(feedback, control_dt);
    w.shift_s += control_dt;
    int status = ACADOS_UNKNOWN;
    if (all_finite(w.measured) && w.prepare(target_velocity)) {
        status = OCP(_acados_solve)(&w.capsule);
        if (status == ACADOS_SUCCESS && !w.read_solution(solution)) {
            status = ACADOS_UNKNOWN;
        }
    }
    if (status != ACADOS_SUCCESS) {
        // Keep the previous accepted primal for the next rollout, never for output.
        OCP(_acados_reset)(&w.capsule, 1, 0, 0, 0);
    }
    return status;
}

bool tracking_effort(
    const Solution & solution, double age_s, const Feedback & feedback,
    const TrackingGains & gains, double power_limit_w, JointValues & effort)
{
    if (!(age_s >= 0.0 && age_s <= prediction_dt)) {
        return false;
    }

    Power power;
    for (std::size_t j = 0; j < joint_count; ++j) {
        const double omega = solution.omega[j] + age_s * solution.accel[j];
        const double omega_error = omega - feedback.omega[j];
        double tau = solution.effort_ff[j];
        if (j < module_count) {
            tau += gains.drive_kd[j] * omega_error;
        } else {
            const auto i = j - module_count;
            // Constant acceleration gives the Hermite segment between x0 and x1.
            const double theta = solution.steer_theta[i] +
                0.5 * age_s * (solution.omega[j] + omega);
            const double theta_error = std::remainder(theta - feedback.steer_theta[i], 2.0 * pi);
            tau += gains.steer_kp[i] * theta_error + gains.steer_kd[i] * omega_error;
        }
        if (!std::isfinite(tau)) {
            return false;
        }
        effort[j] = std::clamp(tau, -solution.torque_limit[j], solution.torque_limit[j]);
        power.add(j, effort[j], feedback.omega[j]);
    }

    if (power.watts() <= power_limit_w) {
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
    for (double & tau : effort) {
        tau *= scale;
    }
    return true;
}

}  // namespace engibot_controller::swerve_mpc
