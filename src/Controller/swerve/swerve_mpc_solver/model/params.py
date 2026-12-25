
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Tuple

_SWERVE_PARAMETERS_DIR = Path(__file__).resolve().parents[2] / "swerve_vehicle_mhe" / "generator"
if str(_SWERVE_PARAMETERS_DIR) not in sys.path:
    sys.path.insert(0, str(_SWERVE_PARAMETERS_DIR))
from swerve_parameters import (
    BODY_VELOCITY_LIMIT, DRIVE_OMEGA_LIMIT, Dynamics, Geometry,
    PREDICTION_DT, STEER_OMEGA_LIMIT)

MODEL_NAME = "swerve_predictive_allocator"
GENERATED_DIR = Path(__file__).resolve().parents[1] / "generated" / MODEL_NAME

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
P_ACCEL_SCALE = slice(38, 46)  # torque limit / inertia, rad/s^2
P_U_SCALE_TJ = P_ACCEL_SCALE  # preserved import name for existing callers
P_RADIUS = 46

NP_STAGE = 47

ALGORITHM = "kinematic_mpc_15_state_mit_aware"
RTI_VARIANT = "kinematic_physical_state_mit_power_derating_v4"

@dataclass(frozen=True)
class PowerLossModel:
    k1_speed_loss: float
    k2_torque_loss: float
    static_loss: float


@dataclass(frozen=True)
class MotorSet:
    drive_torque_limit: Tuple[float, float, float, float] = (10.0, 10.0, 10.0, 10.0)
    # 实测转向轴力矩饱和约 1.89 Nm（2026-12-25 波形辨识）；生成后与运行时的
    # Solver 构造函数覆盖保持一致。
    steer_torque_limit: Tuple[float, float, float, float] = (1.8, 1.8, 1.8, 1.8)
    drive_omega_limit: Tuple[float, float, float, float] = DRIVE_OMEGA_LIMIT
    steer_omega_limit: Tuple[float, float, float, float] = STEER_OMEGA_LIMIT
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
    body_velocity_limit: Tuple[float, float, float] = BODY_VELOCITY_LIMIT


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
    prediction_dt: float = PREDICTION_DT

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
    model_name: str = MODEL_NAME
    code_export_directory: str = str(GENERATED_DIR)
    json_file: str = str(GENERATED_DIR / f"acados_ocp_{MODEL_NAME}.json")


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













