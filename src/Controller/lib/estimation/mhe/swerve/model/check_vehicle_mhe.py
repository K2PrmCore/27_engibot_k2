"""Cross-check the delivered MHE and allocator data without building either solver."""
import json
import math
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
SHARED_PARAMETERS_DIR = ROOT.parents[2] / "model" / "swerve"
if str(SHARED_PARAMETERS_DIR) not in sys.path:
    sys.path.insert(0, str(SHARED_PARAMETERS_DIR))
from swerve_parameters import DEFAULT_DYNAMICS, DEFAULT_GEOMETRY, PREDICTION_DT

# The allocator JSON and its runtime parameter layout are only read here for
# cross-checking; MHE does not import the allocator model source directory.
ALLOCATOR_JSON = (
    ROOT.parents[2] / "control/mpc/swerve/generated/swerve_predictive_allocator"
    / "acados_ocp_swerve_predictive_allocator.json"
)
ALLOCATOR_RADIUS = 46
ALLOCATOR_DRIVE_TAU_C_SCALE = 35
ALLOCATOR_STEER_TAU_C_SCALE = 36


def main():
    directory = ROOT / "generated/swerve_vehicle_mhe"
    model = (directory / "model.hpp").read_text()
    ocp = json.loads((directory / "acados_ocp_swerve_vehicle_mhe.json").read_text())
    assert ocp["name"] == "swerve_vehicle_mhe"
    expected = dict(nx=50, nu=30, np=19, ny=56, ny_0=106, ny_e=24, N=20, nbx_0=35)
    for name, value in expected.items():
        assert ocp["dims"][name] == value, name
    assert ocp["constraints"]["idxbx_0"] == list(range(15, 50))
    assert ocp["solver_options"]["cost_scaling"] == [1.0] * 21

    def values(name):
        line = next(line for line in model.splitlines() if re.search(r"\b" + name + r"[ ={]", line))
        if "{" in line:
            return tuple(float(v) for v in line.split("{")[1].split("}")[0].split(","))
        return float(line.split("=")[1].rstrip(";"))

    x, y = zip(*DEFAULT_GEOMETRY.xy_tuple)
    assert values("mx") == x and values("my") == y
    for key in ("mass", "yaw_inertia", "drive_eff_inertia", "steer_eff_inertia",
                "drive_b", "steer_b", "drive_tau_c", "steer_tau_c", "drive_tau_0", "steer_tau_0"):
        assert values(key) == getattr(DEFAULT_DYNAMICS, key), key
    for suffix in ("_0", "", "_e"):
        src = directory / "swerve_vehicle_mhe_cost" / f"swerve_vehicle_mhe_cost_y{suffix}_fun.c"
        literals = {abs(float(n)) for n in re.findall(
            r"[+-]?\d+\.\d+(?:[Ee][+-]?\d+)?", src.read_text())}
        for offset in set(map(abs, x + y)):
            assert any(math.isclose(offset, literal, rel_tol=1e-12) for literal in literals), src

    allocator = json.loads(ALLOCATOR_JSON.read_text())
    a = allocator["parameter_values"]
    p = ocp["parameter_values"]
    assert len(a) == 47 and len(p) == 19
    assert a[ALLOCATOR_RADIUS] == values("wheel_radius") == DEFAULT_GEOMETRY.wheel_d_radius
    assert p[8] == values("dt") == PREDICTION_DT
    assert p[9:13] == [a[ALLOCATOR_DRIVE_TAU_C_SCALE]] * 4 == [values("wheel_deadband")] * 4
    assert p[13:17] == [a[ALLOCATOR_STEER_TAU_C_SCALE]] * 4 == [values("steer_deadband")] * 4
    assert all(dt == p[8] for dt in allocator["solver_options"]["time_steps"])
    print("Vehicle MHE and allocator agree on k2 geometry, nominal data and dimensions")


if __name__ == "__main__":
    main()
