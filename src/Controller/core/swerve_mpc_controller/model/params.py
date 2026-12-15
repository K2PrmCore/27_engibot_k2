
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Tuple

PI = math.pi
HALF_PI = PI / 2.0
MODULES = 4

# for x
V_BODY = slice(0, 3)
DRIVE_OMEGA = slice(3, 7)
STEER_THETA = slice(7, 11)
STEER_OMEGA = slice(11, 15)

NX_PHYS = 15

# for u
A_DRIVE = slice(0, 4)
A_STEER = slice(4, 8)

NU_PHYS = 8

# parameter
P_D_J = slice(0, 4)
P_S_J = slice(4, 8)
P_B_TARGET_V = slice(8, 11)
P_D_TAU0 = slice(11, 15)
P_S_TAU0 = slice(15, 19)
P_D_B = slice(19, 23)
P_S_B = slice(23, 27)
P_D_TAUC = slice(27, 31)
P_S_TAUC = slice(31, 35)
P_D_TAUC_SCALE = 35
P_S_TAUC_SCALE = 36
P_POWER_LIMIT = 37
P_U_SCALE_TJ = slice(38, 46)
P_RADIUS = 46

NP_STAGE = 47

ALGORITHM = "kinematic_mpc_15_state_mit_aware"
RTI_VARIANT = "kinematic_physical_state_mit_power_derating_v4"

########

@dataclass(frozen=True)
class Geometry:
    # R2 steering pivots. The fixed Jacobian neglects the ±0.279 mm local wheel offset.
    wheel_center_spacing_x: float = 0.360
    wheel_center_spacing_y: float = 0.370
    wheel_d_radius: float = 0.065

    @property
    def xy_tuple(self) -> Tuple[Tuple[float, float], ...]:
        hx, hy = self.wheel_center_spacing_x * 0.5, self.wheel_center_spacing_y * 0.5
        #FL, RL, RR, FR
        return ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))

@dataclass(frozen=True)
class Dynamics:
    drive_eff_inertia: Tuple[float, float, float, float] = (0.006, 0.006, 0.006, 0.006)
    steer_eff_inertia: Tuple[float, float, float, float] = (0.02, 0.02, 0.02, 0.02)
    drive_b: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    drive_tau_c: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    drive_tau_0: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    steer_b: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    steer_tau_c: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    steer_tau_0: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)

    drive_coulomb_scale: float = 0.20
    steer_coulomb_scale: float = 0.10

    # Reference only: complete R2, all joints locked at q=0, yaw about dummy_link Z.
    # The kinematic allocator uses the per-axis effective inertias above, not these values.
    mass: float = 27.781566478551635
    yaw_inertia: float = 1.4235428583830672


@dataclass(frozen=True)
class PowerLossModel:
    k1_speed_loss: float
    k2_torque_loss: float
    static_loss: float


@dataclass(frozen=True)
class MotorSet:
    drive_torque_limit: Tuple[float, float, float, float] = (10.0, 10.0, 10.0, 10.0)
    steer_torque_limit: Tuple[float, float, float, float] = (5.0, 5.0, 5.0, 5.0)
    drive_omega_limit: Tuple[float, float, float, float] = (243.605359, 243.605359, 243.605359, 243.605359)
    steer_omega_limit: Tuple[float, float, float, float] = (50.0, 50.0, 50.0, 50.0)
    drive_power: PowerLossModel = field(default_factory=lambda: PowerLossModel(0.060, 0.8264462809917354, 1.0))
    steer_power: PowerLossModel = field(default_factory=lambda: PowerLossModel(0.015, 2.448979591836735, 1.0))


@dataclass(frozen=True)
class MeasurementConfig:
    drive_omega_lpf_tau: float = 0.005
    gyro_wz_lpf_tau: float = 0.0


@dataclass(frozen=True)
class ConstraintConfig:
    whole_power_max: float = 300.0
    drive_power_max: float = 50.0
    whole_power_margin: float = 8.0
    drive_power_margin: float = 3.0
    exact_power_tolerance: float = 1.0e-6
    body_velocity_limit: Tuple[float, float, float] = (5.0, 5.0, 5.0)


@dataclass(frozen=True)
class WeightConfig:
    q_body_velocity: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    q_drive_omega: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    q_steer_theta: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)

    q_power_derating: float = 1.0

    q_drive_accel: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    q_steer_accel: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)


@dataclass(frozen=True)
class SolverConfig:
    horizon_steps: int = 12
    prediction_dt: float = 0.010

    QP_solver: str = "PARTIAL_CONDENSING_HPIPM"
    HPIPM_mode: str = "SPEED"

    QP_solver_cond_N: int = 4
    QP_solver_iter_max: int = 30
    QP_solver_warm_start: int = 0
    QP_solver_ric_alg: int = 0
    QP_solver_cond_ric_alg: int = 0

    QP_tol_stat: float = 1.0e-5
    QP_tol_eq: float = 1.0e-5
    QP_tol_ineq: float = 1.0e-5
    QP_tol_comp: float = 1.0e-5

    print_level: int = 0
    model_name: str = "swerve_predictive_allocator"
    code_export_directory: str = "c_generated_code_swerve_predictive_allocator"
    json_file: str = "../generated/config/acados_ocp_swerve_predictive_allocator.json"


@dataclass(frozen=True)
class BenchmarkConfig:
    plant_dt: float = 0.001          # plant integration step (1 kHz)
    solver_dt: float = 0.004         # solver call cadence (250 Hz)
    duration: float = 5.0
    static_samples: int = 10000
    robustness_samples: int = 3000
    seed: int = 42
    drive_v_noise_std: float = 0.20
    steer_v_noise_std: float = 0.05
    steer_theta_noise_std: float = 0.001
    gyro_wz_noise_std: float = 0.002

########

@dataclass(frozen=True)
class Params:
    geometry: Geometry = field(default_factory=Geometry)
    dynamics: Dynamics = field(default_factory=Dynamics)
    motors: MotorSet = field(default_factory=MotorSet)
    measurement: MeasurementConfig = field(default_factory=MeasurementConfig)
    constraints: ConstraintConfig = field(default_factory=ConstraintConfig)
    weights: WeightConfig = field(default_factory=WeightConfig)
    solver: SolverConfig = field(default_factory=SolverConfig)
    benchmark: BenchmarkConfig = field(default_factory=BenchmarkConfig)


DEFAULT_PARAMS = Params()













