
from __future__ import annotations

import argparse
from dataclasses import dataclass
import importlib.metadata
from pathlib import Path
import sys
import time
from typing import Optional, Sequence
import numpy as np

MODEL_DIR = Path(__file__).resolve().parents[1] / "model"
if str(MODEL_DIR) not in sys.path:
    sys.path.insert(0, str(MODEL_DIR))
try:
    from .params import (DEFAULT_PARAMS, Params,
                         PI, HALF_PI, MODULES,
                         V_BODY, DRIVE_OMEGA, STEER_THETA, STEER_OMEGA, NX_PHYS,
                         A_DRIVE, A_STEER, NU_PHYS,
                         P_D_J, P_D_TAU0, P_D_B, P_D_TAUC, P_D_TAUC_SCALE,
                         P_S_J, P_S_TAU0, P_S_B, P_S_TAUC, P_S_TAUC_SCALE,
                         P_B_TARGET_V, P_ACCEL_SCALE, P_RADIUS, NP_STAGE,
                         P_POWER_LIMIT, RTI_VARIANT)
    from .controller_core import (RawFeedback, PreparedOCP, KinematicRTICore,
                                  KinematicModel, cost_weight_diagonals)

except ImportError:
    from params import (DEFAULT_PARAMS, Params,
                         PI, HALF_PI, MODULES,
                         V_BODY, DRIVE_OMEGA, STEER_THETA, STEER_OMEGA, NX_PHYS,
                         A_DRIVE, A_STEER, NU_PHYS,
                         P_D_J, P_D_TAU0, P_D_B, P_D_TAUC, P_D_TAUC_SCALE,
                         P_S_J, P_S_TAU0, P_S_B, P_S_TAUC, P_S_TAUC_SCALE,
                         P_B_TARGET_V, P_ACCEL_SCALE, P_RADIUS, NP_STAGE,
                         P_POWER_LIMIT, RTI_VARIANT)
    from controller_core import (RawFeedback, PreparedOCP, KinematicRTICore,
                                  KinematicModel, cost_weight_diagonals)


@dataclass
class RTIResult:
    u: np.ndarray; drive_accel: np.ndarray; steer_accel: np.ndarray
    drive_torque: np.ndarray; steer_torque: np.ndarray
    predicted_power: float; drive_power: float; steer_power: float
    body_velocity: np.ndarray; target_velocity: np.ndarray
    fk_residual_rms: float################################
    success: bool; fallback: bool
    exact_power_projection: bool; exact_power_scale: float##########################
    solve_us: float; backend_setup_time_us: float; backend_solve_time_us: float#########################
    qp_iterations: float; horizon_cost: float; status: int; note: str################################
    backend: str = "acados_hpipm"; rti_variant: str = RTI_VARIANT # 运动学残差的均方根

def acados_version() -> str:
    for name in ("acados_template", "acados-template"):
        try: return importlib.metadata.version(name)
        except Exception: pass
    return "unknown"

def require_acados():
    try:
        import casadi as ca
        from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
    except Exception as exc:
        raise RuntimeError(f"CasADi/acados_template 导入失败：{exc!r}") from exc
    return ca, AcadosModel, AcadosOcp, AcadosOcpSolver

def parameter_dimension() -> int: return NP_STAGE

def generation_paths(params: Params = DEFAULT_PARAMS, export_dir: Optional[str] = None,
                     json_file: Optional[str] = None) -> tuple[Path, Path]:
    directory = Path(export_dir or params.solver.code_export_directory).resolve()
    if json_file is not None:
        json_path = Path(json_file).resolve()
    elif export_dir is not None:
        json_path = directory / f"acados_ocp_{params.solver.model_name}.json"
    else:
        json_path = Path(params.solver.json_file).resolve()
    return directory, json_path

def build_ocp(params: Params = DEFAULT_PARAMS, export_dir: Optional[str] = None):
    ca, AcadosModel, AcadosOcp, _ = require_acados()
    nx, nu, N = NX_PHYS, NU_PHYS, params.solver.horizon_steps
    x, u_normalized, p = ca.SX.sym("x", nx), ca.SX.sym("u", nu), ca.SX.sym("P", NP_STAGE)

    # Runtime symbolic parameters:
    Jd, Js = p[P_D_J], p[P_S_J]
    cmd_vel = p[P_B_TARGET_V]
    drive_tau0 = p[P_D_TAU0]
    steer_tau0 = p[P_S_TAU0]
    drive_b = p[P_D_B]
    steer_b = p[P_S_B]
    drive_tauc = p[P_D_TAUC]
    steer_tauc = p[P_S_TAUC]
    drive_deadband = p[P_D_TAUC_SCALE]
    steer_deadband = p[P_S_TAUC_SCALE]
    total_power_limit = p[P_POWER_LIMIT]
    drive_power_limit = max(
        0.0, params.constraints.drive_power_max - params.constraints.drive_power_margin
    )
    R = p[P_RADIUS]
    xy = np.asarray(params.geometry.xy_tuple, float)
    xm, ym = xy[:, 0], xy[:, 1]
    dt = params.solver.prediction_dt

    # Kinematic state blocks
    v_body, drive_omega, steer_theta, steer_omega = x[V_BODY], x[DRIVE_OMEGA], x[STEER_THETA], x[STEER_OMEGA]
    c, s = ca.cos(steer_theta), ca.sin(steer_theta)
    accel_scale = p[P_ACCEL_SCALE]
    drive_accel, steer_accel = u_normalized[A_DRIVE] * accel_scale[A_DRIVE], u_normalized[A_STEER] * accel_scale[A_STEER]

    # Friction terms (smooth tanh for Coulomb transition)
    drive_friction = drive_b * drive_omega + drive_tauc * ca.tanh(drive_omega / drive_deadband) + drive_tau0
    steer_friction = steer_b * steer_omega + steer_tauc * ca.tanh(steer_omega / steer_deadband) + steer_tau0

    drive_tau_requested = Jd * drive_accel + drive_friction
    steer_tau_requested = Js * steer_accel + steer_friction

    # power
    drive_power_model, steer_power_model = params.motors.drive_power, params.motors.steer_power
    p_quadratic = (drive_power_model.k2_torque_loss * (drive_tau_requested.T @ drive_tau_requested) +
                   steer_power_model.k2_torque_loss * (steer_tau_requested.T @ steer_tau_requested))
    p_linear = drive_tau_requested.T @ drive_omega + steer_tau_requested.T @ steer_omega
    p_idle = (drive_power_model.k1_speed_loss * ca.sum1(ca.fabs(drive_omega)) + 4 * drive_power_model.static_loss +
              steer_power_model.k1_speed_loss * ca.sum1(ca.fabs(steer_omega)) + 4 * steer_power_model.static_loss)
    power_total = p_quadratic + p_linear + p_idle

    # power of drive
    p_quadratic_d = drive_power_model.k2_torque_loss * (drive_tau_requested.T @ drive_tau_requested)
    p_linear_d = drive_tau_requested.T @ drive_omega
    p_idle_d = drive_power_model.k1_speed_loss * ca.sum1(ca.fabs(drive_omega)) + 4 * drive_power_model.static_loss
    power_drive = p_quadratic_d + p_linear_d + p_idle_d

    tol = params.constraints.exact_power_tolerance
    def lambda_for_limit(quadratic, linear, idle, limit):
        available = limit - idle
        quadratic_regularized = quadratic + 1.0e-12
        # quadratic 二次求根公式
        root_quad = (-linear + ca.sqrt(ca.fmax(
            0.0, linear**2 + 4.0 * quadratic_regularized * available))) / (
            2.0 * quadratic_regularized)
        # linear
        linear_power_eps = 1.0e-12
        root_linear = ca.if_else(
            linear > linear_power_eps,
            available / ca.fmax(linear, linear_power_eps),
            1.0,
        )

        root = ca.if_else(quadratic > 1.0e-14, root_quad, root_linear)
        root = ca.fmin(1.0, ca.fmax(0.0, root))

        # disc 判别式
        discriminant = linear**2 + 4.0 * quadratic * available
        no_solution = ca.logic_or(idle > limit + tol, discriminant < 0.0)
        return ca.if_else(no_solution, 0.0, root)


    lambda_total = lambda_for_limit(
        p_quadratic, p_linear, p_idle, total_power_limit
    )
    lambda_drive = lambda_for_limit(
        p_quadratic_d, p_linear_d, p_idle_d, drive_power_limit
    )

    both_within_limit = ca.logic_and(
        power_total <= total_power_limit + tol,
        power_drive <= drive_power_limit + tol,
    )
    power_lambda = ca.if_else(
        both_within_limit, 1.0, ca.fmin(lambda_total, lambda_drive)
    )

    drive_tau_applied = power_lambda * drive_tau_requested
    steer_tau_applied = power_lambda * steer_tau_requested
    derating = 1.0 - power_lambda

    drive_accel_applied = (drive_tau_applied - drive_friction) / Jd
    steer_accel_applied = (steer_tau_applied - steer_friction) / Js
    drive_omega_next = drive_omega + dt * drive_accel_applied
    steer_theta_next = steer_theta + dt * steer_omega + 0.5 * dt * dt * steer_accel_applied
    steer_omega_next = steer_omega + dt * steer_accel_applied
    J_body_to_wheel = np.zeros((8,3))
    delta_v8 = ca.SX.zeros(8)
    for i in range(4):
        J_body_to_wheel[2*i, :] = [1, 0, -ym[i]]; J_body_to_wheel[2*i+1, :] = [0, 1, xm[i]]
        delta_v8[2*i] = R * (drive_omega_next[i] * ca.cos(steer_theta_next[i]) - drive_omega[i] * c[i])
        delta_v8[2*i+1] = R * (drive_omega_next[i] * ca.sin(steer_theta_next[i]) - drive_omega[i] * s[i])
    v_body_next = v_body + ca.DM(np.linalg.pinv(J_body_to_wheel)) @ delta_v8
    x_next = ca.vertcat(v_body_next, drive_omega_next, steer_theta_next, steer_omega_next)
    model = AcadosModel()
    model.name = params.solver.model_name
    model.x = x
    model.u = u_normalized
    model.p = p
    # disc 离散 dynamic expression 表达式
    model.disc_dyn_expr = x_next

    model.cost_y_expr = ca.vertcat(v_body, drive_omega, steer_theta, derating, drive_accel, steer_accel)
    model.cost_y_expr_e = ca.vertcat(v_body, drive_omega, steer_theta)

    # constraint 约束 h( , )
    model.con_h_expr = ca.vertcat(drive_tau_requested, steer_tau_requested)

    model.con_h_expr_0 = model.con_h_expr


    ocp = AcadosOcp()
    ocp.model = model
    so = ocp.solver_options
    so.N_horizon = N
    so.tf = N * params.solver.prediction_dt
    so.integrator_type = "DISCRETE"
    so.nlp_solver_type = "SQP_RTI"
    so.qp_solver = params.solver.QP_solver
    so.qp_solver_cond_N = int(min(max(params.solver.QP_solver_cond_N, 1), N))
    so.qp_solver_iter_max = params.solver.QP_solver_iter_max
    so.qp_solver_warm_start = params.solver.QP_solver_warm_start
    so.qp_solver_ric_alg = params.solver.QP_solver_ric_alg
    so.qp_solver_cond_ric_alg = params.solver.QP_solver_cond_ric_alg
    so.hpipm_mode = params.solver.HPIPM_mode
    so.qp_solver_tol_stat = params.solver.QP_tol_stat
    so.qp_solver_tol_eq = params.solver.QP_tol_eq
    so.qp_solver_tol_ineq = params.solver.QP_tol_ineq
    so.qp_solver_tol_comp = params.solver.QP_tol_comp
    so.print_level = params.solver.print_level


    # ---- Cost weights & references ----
    weight_stage, weight_terminal = cost_weight_diagonals(params)

    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.W = np.diag(weight_stage)
    ocp.cost.yref = np.zeros(20)

    ocp.cost.cost_type_e = "NONLINEAR_LS"
    ocp.cost.W_e = np.diag(weight_terminal)
    ocp.cost.yref_e = np.zeros(11)


    # ---- Bounds ------------------------------------------------------------
    ocp.constraints.x0 = np.zeros(nx)
    torque_limit = np.r_[np.asarray(params.motors.drive_torque_limit),
                         np.asarray(params.motors.steer_torque_limit)]
    ocp.constraints.lh = -torque_limit
    ocp.constraints.uh = torque_limit
    ocp.constraints.lh_0 = -torque_limit
    ocp.constraints.uh_0 = torque_limit
    ocp.constraints.idxbx = np.r_[np.arange(DRIVE_OMEGA.start, DRIVE_OMEGA.stop),
                                  np.arange(STEER_OMEGA.start, STEER_OMEGA.stop)]
    ocp.constraints.lbx = -np.r_[np.asarray(params.motors.drive_omega_limit),
                                  np.asarray(params.motors.steer_omega_limit)]
    ocp.constraints.ubx = -ocp.constraints.lbx
    ocp.constraints.idxbx_e = ocp.constraints.idxbx.copy()
    ocp.constraints.lbx_e = ocp.constraints.lbx.copy()
    ocp.constraints.ubx_e = ocp.constraints.ubx.copy()
    ocp.constraints.idxbu = np.arange(nu)
    ocp.constraints.lbu = -np.ones(nu)
    ocp.constraints.ubu = np.ones(nu)

    # Default parameter values
    p_def = np.zeros(NP_STAGE)
    p_def[P_RADIUS] = params.geometry.wheel_d_radius
    p_def[P_D_J] = params.dynamics.drive_eff_inertia
    p_def[P_S_J] = params.dynamics.steer_eff_inertia
    p_def[P_D_TAU0] = params.dynamics.drive_tau_0
    p_def[P_S_TAU0] = params.dynamics.steer_tau_0
    p_def[P_D_B] = params.dynamics.drive_b
    p_def[P_S_B] = params.dynamics.steer_b
    p_def[P_D_TAUC] = params.dynamics.drive_tau_c
    p_def[P_S_TAUC] = params.dynamics.steer_tau_c
    p_def[P_D_TAUC_SCALE] = params.dynamics.drive_coulomb_scale
    p_def[P_S_TAUC_SCALE] = params.dynamics.steer_coulomb_scale
    p_def[P_POWER_LIMIT] = max(
        0.0, params.constraints.whole_power_max - params.constraints.whole_power_margin)
    p_def[P_ACCEL_SCALE] = np.r_[
        np.asarray(params.motors.drive_torque_limit) /
        np.asarray(params.dynamics.drive_eff_inertia),
        np.asarray(params.motors.steer_torque_limit) /
        np.asarray(params.dynamics.steer_eff_inertia)]
    ocp.parameter_values = p_def

    directory = Path(export_dir or params.solver.code_export_directory).resolve()
    try: ocp.code_gen_options.code_export_directory = str(directory)
    except Exception: ocp.code_export_directory = str(directory)
    return ocp


def generate_c_code(params: Params = DEFAULT_PARAMS, export_dir: Optional[str] = None,
                    json_file: Optional[str] = None, build: bool = False,
                    verbose: bool = True) -> Path:
    _,_,_,Solver = require_acados()
    directory, json_path = generation_paths(params, export_dir, json_file)

    ocp = build_ocp(params, str(directory))
    ocp.code_gen_options.json_file = str(json_path)
    Solver.generate(ocp, verbose=verbose)

    if build: Solver.build(str(directory), with_cython=False, verbose=verbose)
    return directory


class AcadosKinematicRTIController:
    def __init__(self, params: Params = DEFAULT_PARAMS, *, generate: bool = True, build: bool = True):
        self.params = params
        self.core = KinematicRTICore(params)
        _,_,_,Solver = require_acados()
        self.version = acados_version()
        directory, json_path = generation_paths(params)
        self.ocp = build_ocp(params, str(directory))
        self.ocp.code_gen_options.json_file = str(json_path)
        self.solver = Solver(self.ocp, build=build, generate=generate,
                             verbose=bool(params.solver.print_level))

    def reset(self) -> None:
        self.core.reset()
        try: self.solver.reset(reset_qp_solver_mem=True)
        except Exception: self.solver.reset()

    def _set_runtime_problem(self, prepared_ocp: PreparedOCP, control_dt: float) -> float:
        start = time.perf_counter_ns()
        N = self.params.solver.horizon_steps

        w_full, w_terminal = cost_weight_diagonals(self.params)
        torque_limit = np.r_[
            np.asarray(self.params.motors.drive_torque_limit, dtype=float),
            np.asarray(self.params.motors.steer_torque_limit, dtype=float)]

        for k in range(N):
            stage_param = prepared_ocp.param.copy()
            self.solver.set(k, "p", stage_param)
            self.solver.cost_set(k, "yref", prepared_ocp.y_ref[k])
            self.solver.cost_set(k, "W", np.diag(w_full))
            self.solver.set(k, "x", prepared_ocp.nominal.x[k])
            # The generated model optimizes dimensionless accelerations
            # (u_hat); p.nominal stores physical SI accelerations for the
            # safety/prediction path.  Keep this conversion at the acados
            # boundary so all downstream MIT and power calculations remain in
            # physical units.
            self.solver.set(k, "u", prepared_ocp.nominal.u[k] / prepared_ocp.param[P_ACCEL_SCALE])
            self.solver.constraints_set(k, "lh", -torque_limit)
            self.solver.constraints_set(k, "uh", torque_limit)
            if k == 0:
                self.solver.constraints_set(k, "lbx", prepared_ocp.measured.x)
                self.solver.constraints_set(k, "ubx", prepared_ocp.measured.x)
        self.solver.set(N, "x", prepared_ocp.nominal.x[N])
        self.solver.cost_set(N, "yref", prepared_ocp.y_ref_terminal)
        self.solver.cost_set(N, "W", np.diag(w_terminal))
        return (time.perf_counter_ns() - start) / 1e3

    def solve(self, raw_feedback: RawFeedback, target_velocity: np.ndarray, power_max: np.ndarray,
              control_dt: float) -> RTIResult:
        start = time.perf_counter_ns()
        prepared_ocp = self.core.prepare(raw_feedback, target_velocity, power_max, control_dt)
        setup = self._set_runtime_problem(prepared_ocp, control_dt)
        t = time.perf_counter_ns()
        error = None
        try: status = int(self.solver.solve())
        except Exception as exc: status = -1; error = exc
        solve_us = (time.perf_counter_ns() - t) / 1e3
        N = self.params.solver.horizon_steps
        solved = status == 0 and error is None
        plan = prepared_ocp.nominal.u.copy()
        cost = float("nan")
        if solved:
            try:
                plan = np.vstack([
                    np.asarray(self.solver.get(k, "u"), float) * prepared_ocp.param[P_ACCEL_SCALE]
                    for k in range(N)])
                if plan.shape != (N, NU_PHYS) or not np.all(np.isfinite(plan)):
                    raise ValueError("acados 解无效")
                cost = float(self.solver.get_cost())
            except Exception as exc: solved = False; error = exc
        candidate_u = plan[0] if solved else np.zeros(NU_PHYS)
        applied_u, power_ok, projected, scale, note = self.core.final_power_safety(
            prepared_ocp.measured, candidate_u, prepared_ocp.target_velocity, prepared_ocp.power_limit)
        accepted = solved and power_ok
        # The next rollout starts from the next measured physical state.
        self.core.last_applied_u = applied_u.copy()
        tau_inertia, tau_friction = self.core.model.mit_torque_affine(
            prepared_ocp.measured.x, applied_u, prepared_ocp.target_velocity)
        if accepted:
            self.core.accept_plan(plan, applied_u, prepared_ocp.measured, prepared_ocp.target_velocity, prepared_ocp.power_limit)
        else:
            self.core.reject_plan()
            try: self.solver.reset(reset_qp_solver_mem=True)
            except Exception: self.solver.reset()
        tau = tau_inertia + tau_friction
        total, drive, steer = self.core.model.power.power_from_torque(
            tau, prepared_ocp.measured.drive_omega, prepared_ocp.measured.steer_omega)
        qpit = 0.0
        try: qpit = float(np.sum(np.asarray(self.solver.get_stats("qp_iter"), float)))
        except Exception: pass
        notes = ["MIT-aware body-velocity MPC with friction-aware torque bounds and dual-layer power"]
        if error is not None: notes.append(f"求解器错误：{error}")
        elif status != 0: notes.append(f"acados status={status}")
        if note: notes.append(note)
        tau_d, tau_s = tau[A_DRIVE], tau[A_STEER]
        fk_rms = float(np.sqrt(np.mean(np.square(self.core.model.fk_residual(prepared_ocp.measured.x, applied_u)))))
        return RTIResult(applied_u, applied_u[A_DRIVE].copy(), applied_u[A_STEER].copy(), tau_d, tau_s,
                         total, drive, steer, prepared_ocp.measured.body_velocity.copy(), prepared_ocp.target_velocity.copy(),
                         fk_rms, accepted, not accepted, projected, scale,
                         (time.perf_counter_ns() - start) / 1e3, setup, solve_us, qpit, cost, status,
                         "; ".join(notes)) 


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--export-dir", default=None,
                    help="override generated C directory (default: package generated/model)")
    ap.add_argument("--json", default=None,
                    help="override acados OCP JSON file (default: inside generated/model)")
    ap.add_argument("--build", action="store_true")
    ap.add_argument("--print-layout", action="store_true")
    a = ap.parse_args(argv)
    if a.print_layout:
        print(f"NX={NX_PHYS}, NU={NU_PHYS}, NP={NP_STAGE}, N={DEFAULT_PARAMS.solver.horizon_steps}")
        print("15-state physical MPC; Hermite references use physical x0 and x1")
        return 0
    print(generate_c_code(export_dir=a.export_dir, json_file=a.json, build=a.build))
    return 0


if __name__ == "__main__": raise SystemExit(main())



