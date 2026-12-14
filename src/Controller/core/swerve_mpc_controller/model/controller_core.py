
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional
import numpy as np

try:
    from .params import (DEFAULT_PARAMS, Params,
                         PI, HALF_PI, MODULES,
                         V_BODY, DRIVE_OMEGA, STEER_THETA, STEER_OMEGA, NX_PHYS,
                         A_DRIVE, A_STEER, NU_PHYS,
                         P_D_J, P_D_TAU0, P_D_B, P_D_TAUC, P_D_TAUC_SCALE,
                         P_S_J, P_S_TAU0, P_S_B, P_S_TAUC, P_S_TAUC_SCALE,
                         P_B_TARGET_V, P_U_SCALE_TJ, P_RADIUS, NP_STAGE, P_POWER_LIMIT)
except ImportError:
    from params import (DEFAULT_PARAMS, Params,
                         PI, HALF_PI, MODULES,
                         V_BODY, DRIVE_OMEGA, STEER_THETA, STEER_OMEGA, NX_PHYS,
                         A_DRIVE, A_STEER, NU_PHYS,
                         P_D_J, P_D_TAU0, P_D_B, P_D_TAUC, P_D_TAUC_SCALE,
                         P_S_J, P_S_TAU0, P_S_B, P_S_TAUC, P_S_TAUC_SCALE,
                         P_B_TARGET_V, P_U_SCALE_TJ, P_RADIUS, NP_STAGE, P_POWER_LIMIT)


def clamp(v: float, lo: float, hi: float) -> float:
    return min(max(float(v), lo), hi)

def wrap(v: float) -> float:
    return math.remainder(float(v), 2.0 * PI)

def wrap_array(v: np.ndarray) -> np.ndarray:
    a = np.asarray(v, dtype=float)
    return np.remainder(a + PI, 2.0 * PI) - PI


@dataclass
class RawFeedback:
    #field是啥？为什么这样用？解释一下这个语法
    drive_omega: np.ndarray = field(default_factory=lambda: np.zeros(MODULES))
    steer_theta: np.ndarray = field(default_factory=lambda: np.zeros(MODULES))
    steer_omega: np.ndarray = field(default_factory=lambda: np.zeros(MODULES))
    gyro_wz: float = 0.0

@dataclass
class MeasuredState:
    body_velocity: np.ndarray
    drive_omega: np.ndarray
    steer_theta: np.ndarray
    steer_omega: np.ndarray

    @property
    def x(self) -> np.ndarray:
        return np.r_[self.body_velocity, self.drive_omega, self.steer_theta,
                     self.steer_omega]


@dataclass
#整组x、u
class NominalTrajectory:
    x: np.ndarray
    u: np.ndarray

@dataclass
#OCP是啥？
class PreparedOCP:
    measured: MeasuredState
    target_velocity: np.ndarray
    power_max: np.ndarray
    power_limit: np.ndarray
    nominal: NominalTrajectory
    y_ref: np.ndarray
    y_ref_terminal: np.ndarray
    param: np.ndarray


class FirstOrderLPF:
    def __init__(self, time_constant: float):
        self.t, self.value = max(float(time_constant), 0.0), None

    def reset(self) -> None:
        self.value = None
    def update(self, raw: np.ndarray, dt: float) -> np.ndarray:
        raw = np.asarray(raw, dtype=float)
        if self.value is None or self.t <= 0.0 or dt <= 0.0:
            self.value = raw.copy()
        else:
            self.value += float(dt) / (self.t + float(dt)) * (raw - self.value)
        return self.value.copy()


def cmd_v_body2wheel(cmd_vel: np.ndarray, xy: np.ndarray):
    cmd_vel = np.asarray(cmd_vel, float)
    vx_wheel = cmd_vel[0] - xy[:, 1] * cmd_vel[2]
    vy_wheel = cmd_vel[1] + xy[:, 0] * cmd_vel[2]
    return vx_wheel, vy_wheel, vx_wheel**2 + vy_wheel**2

def align_targets(cmd_vel: np.ndarray, xy: np.ndarray):
    #align是啥意思？nrm呢？
    vx_wheel, vy_wheel, _ = cmd_v_body2wheel(cmd_vel, xy)
    nrm = np.sqrt(vx_wheel**2 + vy_wheel**2) + 1e-12
    return np.column_stack([vx_wheel / nrm, vy_wheel / nrm])

def nearest_steer_theta(cmd_vel: np.ndarray, anchor_angle: np.ndarray, xy: np.ndarray):
    vx_wheel, vy_wheel, _ = cmd_v_body2wheel(cmd_vel, xy)
    wheel_velocity_theta = np.arctan2(vy_wheel, vx_wheel)
    anchor = np.asarray(anchor_angle, float)
    #empty_like是啥？anchor是啥意思？锚点？
    out = np.empty_like(anchor)
    # for i, (b, a) in enumerate(zip(wheel_velocity_theta, anchor))这一句都要解释。
    for i, (b, a) in enumerate(zip(wheel_velocity_theta, anchor)):
        raw = float(b - a)
        steer_theta_delta = math.remainder(raw, PI)

        if abs(abs(steer_theta_delta) - 0.5 * PI) <= 0.10:
            candidates = (a + 0.5 * PI, a - 0.5 * PI)
            ca, cb = candidates
            if abs(ca) < abs(cb) - 1.0e-12:
                out[i] = ca
            elif abs(cb) < abs(ca) - 1.0e-12:
                out[i] = cb
            else:
                out[i] = ca if raw >= 0.0 else cb
        else:
            out[i] = a + steer_theta_delta
    return out


class MeasurementProcessor:
    def __init__(self, params: Params):
        self.p = params
        self.drive_lpf = FirstOrderLPF(params.measurement.drive_omega_lpf_tau)
        self.gyro_lpf = FirstOrderLPF(params.measurement.gyro_wz_lpf_tau)
        self.continuous_steer_theta =  np.zeros(MODULES)
        self.initialized = False
        hx, hy = params.geometry.wheel_center_spacing_x * 0.5, params.geometry.wheel_center_spacing_y * 0.5
        self.xy = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]], dtype=float)

    def reset(self) -> None:
        self.drive_lpf.reset()
        self.gyro_lpf.reset()
        self.continuous_steer_theta.fill(0)
        self.initialized = False

    def process(self, raw: RawFeedback, dt: float) -> MeasuredState:
        filtered_drive_omega = self.drive_lpf.update(raw.drive_omega, dt)
        filtered_wz = float(self.gyro_lpf.update(np.array([raw.gyro_wz]), dt)[0])
        raw_angle = np.asarray(raw.steer_theta, dtype=float)
        if not self.initialized:
            self.continuous_steer_theta = raw_angle.copy()
            self.initialized = True
        else:
            self.continuous_steer_theta += wrap_array(raw_angle - self.continuous_steer_theta)

        c = np.cos(self.continuous_steer_theta)
        s = np.sin(self.continuous_steer_theta)
        R = self.p.geometry.wheel_d_radius
        vx = R * np.mean(filtered_drive_omega * c) + np.mean(self.xy[:, 1]) * filtered_wz
        vy = R * np.mean(filtered_drive_omega * s) - np.mean(self.xy[:, 0]) * filtered_wz
        body_velocity = np.array([vx, vy, filtered_wz])
        return MeasuredState(body_velocity, filtered_drive_omega, self.continuous_steer_theta.copy(),
                             np.asarray(raw.steer_omega, float).copy())


class PowerModel:
    def __init__(self, params: Params):
        self.p = params

    def power_from_torque(self, tau: np.ndarray, drive_omega: np.ndarray, steer_omega: np.ndarray):
        tau = np.asarray(tau, float)
        tau_d, tau_s = tau[A_DRIVE], tau[A_STEER]
        dp, sp = self.p.motors.drive_power, self.p.motors.steer_power
        p_d = float(np.sum(tau_d * drive_omega + dp.k1_speed_loss * np.abs(drive_omega) +
                           dp.k2_torque_loss * tau_d**2 + dp.static_loss))
        p_s = float(np.sum(tau_s * steer_omega + sp.k1_speed_loss * np.abs(steer_omega) +
                           sp.k2_torque_loss * tau_s**2 + sp.static_loss))

        return p_d + p_s, p_d, p_s

    def derating_factor_lambda(self, tau: np.ndarray, x: np.ndarray, limit: np.ndarray, tol: float = 1e-6):
        tau = np.asarray(tau, float)
        drive_omega, steer_omega = x[DRIVE_OMEGA], x[STEER_OMEGA]
        p_totall, p_d, _ = self.power_from_torque(tau, drive_omega, steer_omega)
        if p_totall <= limit[0] + tol and p_d <= limit[1] + tol :
            return 1.0
        dp, sp = self.p.motors.drive_power, self.p.motors.steer_power
        tau_d, tau_s = tau[A_DRIVE], tau[A_STEER]
        a = float(dp.k2_torque_loss * np.sum(tau_d**2) + sp.k2_torque_loss * np.sum(tau_s**2))
        b = float(np.sum(tau_d * drive_omega) + np.sum(tau_s * steer_omega))
        c = float(dp.k1_speed_loss * np.sum(np.abs(drive_omega)) + 4 * dp.static_loss +
                  sp.k1_speed_loss * np.sum(np.abs(steer_omega)) + 4 * sp.static_loss)
        if c > limit[0] + tol:
            return 0.0
        disc = b * b - 4.0 * a * (c - limit[0])
        if disc < 0.0:
            return 0.0

        d_a = float(dp.k2_torque_loss * np.sum(tau_d**2))
        d_b = float(np.sum(tau_d * drive_omega))
        d_c = float(dp.k1_speed_loss * np.sum(np.abs(drive_omega)) + 4 * dp.static_loss)
        if d_c > limit[1] + tol:
            return 0.0
        d_disc = d_b * d_b - 4.0 * d_a * (d_c - limit[1])
        if d_disc < 0.0:
            return 0.0
        
        torque_scale = (-b + math.sqrt(max(0.0, disc))) / (2.0 * a) if a > 1e-12 else (limit[0] - c) / max(b, 1e-12)
        d_torque_scale = (-d_b + math.sqrt(max(0.0, d_disc))) / (2.0 * d_a) if d_a > 1e-12 else (limit[1] - d_c) / max(d_b, 1e-12)

        return min(max(0.0, min(1.0, float(torque_scale))), max(0.0, min(1.0, float(d_torque_scale))))


class KinematicModel:
    #KinematicModel啥意思？
    def __init__(self, params: Params):
        self.p = params
        hx, hy = params.geometry.wheel_center_spacing_x * 0.5, params.geometry.wheel_center_spacing_y * 0.5
        self.xy = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]], dtype=float)
        J_body_to_wheel = np.zeros((8, 3))
        for i in range(4):
            #[2 * i, :]解释。
            J_body_to_wheel[2 * i, :] = [1.0, 0.0, -self.xy[i, 1]]
            J_body_to_wheel[2 * i + 1, :] = [0.0, 1.0, self.xy[i, 0]]
        self.J_wheel_to_body = np.linalg.pinv(J_body_to_wheel)
        self.power = PowerModel(params)

    def friction(self, x: np.ndarray):
        #friction啥意思？
        d = self.p.dynamics
        tau_friction_drive = (np.asarray(d.drive_b) * x[DRIVE_OMEGA] + 
              np.asarray(d.drive_tau_c) * np.tanh(x[DRIVE_OMEGA] / d.drive_coulomb_scale) + 
              np.asarray(d.drive_tau_0))
        tau_friction_steer = (np.asarray(d.steer_b) * x[STEER_OMEGA] + 
              np.asarray(d.steer_tau_c) * np.tanh(x[STEER_OMEGA] / d.steer_coulomb_scale) + 
              np.asarray(d.steer_tau_0))
        return tau_friction_drive, tau_friction_steer

    def mit_torque_affine(self, x: np.ndarray, u: np.ndarray, command: np.ndarray):
        d = self.p.dynamics
        Jd = np.asarray(d.drive_eff_inertia, float)
        Js = np.asarray(d.steer_eff_inertia, float)
        tau_friction_drive, tau_friction_steer = self.friction(x)
        tau_inertia = np.r_[Jd * u[A_DRIVE], Js * u[A_STEER]]
        return tau_inertia, np.r_[tau_friction_drive, tau_friction_steer]

    def step(self, x: np.ndarray, u: np.ndarray, dt: float, 
             command: np.ndarray, power_limit: np.ndarray) -> np.ndarray:
        x = np.asarray(x, float)
        u = np.asarray(u, float)
        v_body, drive_omega, steer_theta, steer_omega = x[V_BODY], x[DRIVE_OMEGA], x[STEER_THETA], x[STEER_OMEGA]
        tau_inertia, tau_friction = self.mit_torque_affine(x, u, command)
        tau_requested = tau_inertia + tau_friction
        torque_scale = self.power.derating_factor_lambda(tau_requested, x, power_limit)
        tau_friction_drive, tau_friction_steer = self.friction(x)
        Jd = np.asarray(self.p.dynamics.drive_eff_inertia, float)
        Js = np.asarray(self.p.dynamics.steer_eff_inertia, float)
        drive_accel_applied = (torque_scale * tau_requested[A_DRIVE] - tau_friction_drive) / Jd
        steer_accel_applied = (torque_scale * tau_requested[A_STEER] - tau_friction_steer) / Js
        drive_omega_new = drive_omega + dt * drive_accel_applied
        steer_theta_new = steer_theta + dt * steer_omega + 0.5 * dt**2 * steer_accel_applied
        steer_omega_new = steer_omega + dt * steer_accel_applied
        wheel_velocity_delta = np.empty(8)
        R = self.p.geometry.wheel_d_radius
        wheel_velocity_delta[::2] = R * (drive_omega_new * np.cos(steer_theta_new) - drive_omega * np.cos(steer_theta))
        wheel_velocity_delta[1::2] = R*(drive_omega_new * np.sin(steer_theta_new) - drive_omega * np.sin(steer_theta))
        return np.r_[v_body + self.J_wheel_to_body @ wheel_velocity_delta, drive_omega_new, steer_theta_new, steer_omega_new]

    def fk_residual(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        v_body, drive_omega, steer_theta = x[V_BODY], x[DRIVE_OMEGA], x[STEER_THETA]
        R = self.p.geometry.wheel_d_radius
        v8 = np.zeros(8)
        for i in range(4):
            v8[2*i] = R * drive_omega[i] * math.cos(steer_theta[i])
            v8[2*i+1] = R * drive_omega[i] * math.sin(steer_theta[i])
        J_body_to_wheel = np.zeros((8, 3))
        for i in range(4):
            J_body_to_wheel[2*i, :] = [1.0, 0.0, -self.xy[i, 1]]
            J_body_to_wheel[2*i+1, :] = [0.0, 1.0, self.xy[i, 0]]
        return v8 - J_body_to_wheel @ v_body


class NominalPlanner:
    def __init__(self, p: Params, model: KinematicModel):
        self.p, self.model = p, model

    def build(self, x0: np.ndarray, last_accepted_plan: Optional[np.ndarray], last_applied_u: np.ndarray,
              control_dt: float, command: np.ndarray, power_limit: np.ndarray,
              #Optional[np.ndarray]？这个build是做什么的？
              target_drive_omega: Optional[np.ndarray] = None,
              target_steer_theta: Optional[np.ndarray] = None,
              force_ik_seed: bool = False) -> NominalTrajectory:
        N, dt = self.p.solver.horizon_steps, self.p.solver.prediction_dt
        _ = last_applied_u
        warm_start = last_accepted_plan is not None and not force_ik_seed
        if warm_start:
            last_accepted_plan = np.asarray(last_accepted_plan, float)
            shift = np.clip(float(control_dt) / dt, 0.0, float(N))
            plan = np.empty((N, NU_PHYS))
            for k in range (N):
                source = k + shift
                if source >= N - 1:
                    plan[k] = last_accepted_plan[N - 1]
                else:
                    lower = max(0, int(np.floor(source)))
                    fraction = source - lower
                    plan[k] = ((1.0 - fraction) * last_accepted_plan[lower] + 
                                fraction * last_accepted_plan[lower + 1])
        else:
            plan = np.zeros((N, NU_PHYS))
        target_drive_omega = None if target_drive_omega is None else np.asarray(target_drive_omega, float)
        target_steer_theta = None if target_steer_theta is None else np.asarray(target_steer_theta, float)
        Jd = np.asarray(self.p.dynamics.drive_eff_inertia, float)
        Js = np.asarray(self.p.dynamics.steer_eff_inertia, float)
        td = np.asarray(self.p.motors.drive_torque_limit, float)
        ts = np.asarray(self.p.motors.steer_torque_limit, float)
        x = np.zeros((N+1, NX_PHYS))
        x[0] = x0
        for k in range(N):
            if not warm_start and target_drive_omega is not None and target_steer_theta is not None:
                remaining = max(dt, (N - k) * dt)
                plan[k, A_DRIVE] = (2.0 * (target_drive_omega - x[k, DRIVE_OMEGA]) / remaining)
                plan[k, A_STEER] = (2.0 * (target_steer_theta - x[k, STEER_THETA]) / remaining**2 -
                                    2.0 * x[k, STEER_OMEGA] / remaining)
            tau_inertia, tau_friction = self.model.mit_torque_affine(x[k], plan[k], command)
            drive_omega_limit = np.asarray(self.p.motors.drive_omega_limit, float)
            steer_omega_limit = np.asarray(self.p.motors.steer_omega_limit, float)
            for ui, xi, inertia, torque, vmax in ((A_DRIVE, DRIVE_OMEGA, Jd, td, drive_omega_limit),
                                                    (A_STEER, STEER_OMEGA, Js, ts, steer_omega_limit)):
                lower = np.maximum.reduce((-torque / inertia, (-torque - tau_friction[ui]) / inertia,
                                            (-vmax - x[k, xi]) / dt))
                upper = np.minimum.reduce((torque / inertia, (torque - tau_friction[ui]) / inertia,
                                            (vmax - x[k, xi]) / dt))
                plan[k, ui] = np.where(lower <= upper,
                                        np.clip(plan[k, ui], lower, upper),
                                        0.0)
            x[k+1] = self.model.step(x[k], plan[k], dt, command, power_limit)
        return NominalTrajectory(x, plan)


class KinematicRTICore:
    def __init__(self, params: Params = DEFAULT_PARAMS):
        self.p, self.model = params, KinematicModel(params)
        self.measurement = MeasurementProcessor(params)
        self.nominal_planner = NominalPlanner(params, self.model)
        self.last_accepted_plan: Optional[np.ndarray] = None
        self.last_applied_u = np.zeros(NU_PHYS)

    def reset(self) -> None:
        self.measurement.reset()
        self.last_accepted_plan = None
        self.last_applied_u.fill(0)

    def clip_accel(self, u: np.ndarray, x: np.ndarray, command: np.ndarray) -> np.ndarray:
        u = np.asarray(u, float).copy()
        tau_inertia, tau_friction = self.model.mit_torque_affine(x, u, command)
        Jd = np.asarray(self.p.dynamics.drive_eff_inertia)
        Js = np.asarray(self.p.dynamics.steer_eff_inertia)
        td = np.asarray(self.p.motors.drive_torque_limit)
        ts = np.asarray(self.p.motors.steer_torque_limit)
        drive_omega_limit = np.asarray(self.p.motors.drive_omega_limit)
        steer_omega_limit = np.asarray(self.p.motors.steer_omega_limit)
        dt = self.p.solver.prediction_dt
        for ui, xi, inertia, torque, vmax in ((A_DRIVE, DRIVE_OMEGA, Jd, td, drive_omega_limit),
                                              (A_STEER, STEER_OMEGA, Js, ts, steer_omega_limit)):
            lower = np.maximum.reduce((-torque / inertia, (-torque - tau_friction[ui]) / inertia,
                                        (-vmax - x[xi]) / dt))
            upper = np.minimum.reduce((torque / inertia, (torque - tau_friction[ui]) / inertia,
                                        (vmax - x[xi]) / dt))
            u[ui] = np.where(lower <= upper, np.clip(u[ui], lower, upper), 0.0)
        return u

    def prepare(self, raw: RawFeedback, command: np.ndarray, power_max: np.ndarray, dt: float) -> PreparedOCP:
        measured = self.measurement.process(raw, dt)
        limit = np.asarray(self.p.constraints.body_velocity_limit, float)
        command = np.clip(np.asarray(command, float), -limit, limit)
        ##
        power_hard_limit = float(power_max[0])
        power_soft_limit = max(0.0, float(power_max[0]) - self.p.constraints.whole_power_margin)
        d_power_hard_limit = float(power_max[1])
        d_power_soft_limit = max(0.0, float(power_max[1]) - self.p.constraints.drive_power_margin)
        ##
        N = self.p.solver.horizon_steps
        ny = 20
        y_ref = np.zeros((N, ny))
        target_steer_theta = nearest_steer_theta(command, measured.steer_theta, self.model.xy)
        vx_wheel, vy_wheel, _ = cmd_v_body2wheel(command, self.model.xy)
        target_drive_omega = np.clip((vx_wheel * np.cos(target_steer_theta) + vy_wheel * np.sin(target_steer_theta)) / self.p.geometry.wheel_d_radius,
                           -np.asarray(self.p.motors.drive_omega_limit),
                           np.asarray(self.p.motors.drive_omega_limit))
        power_limit = [power_soft_limit, d_power_soft_limit]
        nominal = self.nominal_planner.build(measured.x, self.last_accepted_plan, self.last_applied_u, dt, command, power_limit,
                                     target_drive_omega, target_steer_theta,
                                     force_ik_seed=self.last_accepted_plan is None)
        for k in range(N):
            y_ref[k, :3] = command
            y_ref[k, 3:7] = target_drive_omega
            y_ref[k, 7:11] = target_steer_theta
        y_ref_terminal = np.zeros(11)
        y_ref_terminal[:3] = command
        y_ref_terminal[3:7] = target_drive_omega
        y_ref_terminal[7:11] = target_steer_theta

        param = np.zeros(NP_STAGE)
        param[P_RADIUS] = self.p.geometry.wheel_d_radius
        param[P_D_J] = self.p.dynamics.drive_eff_inertia
        param[P_S_J] = self.p.dynamics.steer_eff_inertia
        param[P_B_TARGET_V] = command
        param[P_D_TAU0] = self.p.dynamics.drive_tau_0
        param[P_S_TAU0] = self.p.dynamics.steer_tau_0
        param[P_D_B] = self.p.dynamics.drive_b
        param[P_S_B] = self.p.dynamics.steer_b
        param[P_D_TAUC] = self.p.dynamics.drive_tau_c
        param[P_S_TAUC] = self.p.dynamics.steer_tau_c
        param[P_D_TAUC_SCALE] = self.p.dynamics.drive_coulomb_scale
        param[P_S_TAUC_SCALE] = self.p.dynamics.steer_coulomb_scale
        param[P_POWER_LIMIT] = power_soft_limit
        param[P_U_SCALE_TJ] = np.r_[np.asarray(self.p.motors.drive_torque_limit) /
                                    np.asarray(self.p.dynamics.drive_eff_inertia),
                                    np.asarray(self.p.motors.steer_torque_limit) /
                                    np.asarray(self.p.dynamics.steer_eff_inertia)]
        return PreparedOCP(
            measured, command,
            np.array([power_hard_limit, d_power_hard_limit], float),
            np.asarray(power_limit, float),
            nominal, y_ref, y_ref_terminal, param,
        )

    def accept_plan(self, plan: np.ndarray, applied: np.ndarray,
                    measured: MeasuredState, command: np.ndarray,
                    power_limit: float) -> None:
        self.last_accepted_plan, self.last_applied_u = np.asarray(plan, float).copy(), np.asarray(applied, float).copy()
        self.last_accepted_plan[0] = self.last_applied_u

    def reject_plan(self) -> None:


        return

    def final_power_safety(self, measured: MeasuredState, candidate: np.ndarray,
                           command: np.ndarray, limit: np.ndarray):
        u = self.clip_accel(candidate, measured.x, command)
        tau_inertia, tau_friction = self.model.mit_torque_affine(measured.x, u, command)
        tau_requested = tau_inertia + tau_friction
        torque_scale = self.model.power.derating_factor_lambda(tau_requested, measured.x, limit,
                                                        self.p.constraints.exact_power_tolerance)
        projected = torque_scale < 1.0 - self.p.constraints.exact_power_tolerance
        if projected:
            lo, hi = 0.0, 1.0
            for _ in range(28):
                mid = 0.5 * (lo + hi)
                tau_inertia_mid, tau_friction_mid = self.model.mit_torque_affine(measured.x, mid * u, command)
                power_total_mid, drive_power_mid, steer_power_mid = self.model.power.power_from_torque(
                    tau_inertia_mid + tau_friction_mid, measured.drive_omega, measured.steer_omega)
                if power_total_mid <= limit[0] and drive_power_mid <= limit[1]: lo = mid
                else: hi = mid
            u *= lo
            tau_inertia, tau_friction = self.model.mit_torque_affine(measured.x, u, command)
            tau_requested = tau_inertia + tau_friction
        checked = self.model.power.power_from_torque(tau_requested, measured.drive_omega, measured.steer_omega)[:2]
        ok = checked[0] <= limit[0] + self.p.constraints.exact_power_tolerance and checked[1] <= limit[1] + self.p.constraints.exact_power_tolerance
        return u, ok, projected, 1.0 if ok else torque_scale, "projeted" if projected else "power wthin limits"

def cost_weight_diagonals(params: Params):
    p = params
    limit = np.asarray(p.constraints.body_velocity_limit, float)
    weight_vel = np.asarray(p.weights.q_body_velocity, float) / limit**2
    xy_abs = np.abs(np.asarray(p.geometry.xy_tuple, float))
    target_drive_omega_limit = np.minimum(np.asarray(p.motors.drive_omega_limit, float),
                                np.hypot(limit[0] + xy_abs[:, 1] * limit[2],
                                limit[1] + xy_abs[:, 0] * limit[2]) / p.geometry.wheel_d_radius)
    weight_drive_ref = np.asarray(p.weights.q_drive_omega, float) / target_drive_omega_limit**2
    weight_steer_ref = np.asarray(p.weights.q_steer_theta, float) / (0.5 * np.pi)**2
    drive_accel_limit = np.asarray(p.motors.drive_torque_limit, float) / np.asarray(p.dynamics.drive_eff_inertia, float)
    steer_accel_limit = np.asarray(p.motors.steer_torque_limit, float) / np.asarray(p.dynamics.steer_eff_inertia, float)
    weight_drive = np.asarray(p.weights.q_drive_accel, float) / drive_accel_limit**2
    weight_steer = np.asarray(p.weights.q_steer_accel, float) / steer_accel_limit**2
    weight_stage = np.r_[weight_vel, weight_drive_ref, weight_steer_ref,
                   p.weights.q_power_derating, weight_drive, weight_steer]
    weight_term = np.r_[weight_vel, weight_drive_ref, weight_steer_ref]
    return weight_stage, weight_term








