from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple


# Shared swerve chassis geometry and nominal physical parameters. The predictive
# allocator and the vehicle MHE read these definitions from this single module;
# model-specific paths, solver options and dedicated parameters stay with each
# model.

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
    # 实测转向轴有效惯量约 8.9e-4 kg·m^2（2026-12-25 波形辨识；旧值 0.02 偏大 22 倍）。
    steer_eff_inertia: Tuple[float, float, float, float] = (0.0009, 0.0009, 0.0009, 0.0009)
    drive_b: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    drive_tau_c: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    drive_tau_0: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    steer_b: Tuple[float, float, float, float] = (0.006, 0.006, 0.006, 0.006)
    steer_tau_c: Tuple[float, float, float, float] = (0.13, 0.13, 0.13, 0.13)
    steer_tau_0: Tuple[float, float, float, float] = (0.017, 0.017, 0.017, 0.017)

    drive_coulomb_scale: float = 0.20
    steer_coulomb_scale: float = 0.10

    # Reference only: complete R2, all joints locked at q=0, yaw about dummy_link Z.
    # The kinematic allocator uses the per-axis effective inertias above, not these values.
    mass: float = 27.781566478551635
    yaw_inertia: float = 1.4235428583830672


# Shared model discretization and physical actuator/chassis limits.
PREDICTION_DT = 0.010
DRIVE_OMEGA_LIMIT = (243.605359, 243.605359, 243.605359, 243.605359)
STEER_OMEGA_LIMIT = (50.0, 50.0, 50.0, 50.0)
BODY_VELOCITY_LIMIT = (5.0, 5.0, 5.0)

DEFAULT_GEOMETRY = Geometry()
DEFAULT_DYNAMICS = Dynamics()
