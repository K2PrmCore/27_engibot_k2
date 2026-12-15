"""Check acados v0.6.0 output without generating, building or executing it."""
import json
from pathlib import Path
import re

import numpy as np

from controller_core import KinematicModel, cost_weight_diagonals
from params import DEFAULT_PARAMS, DRIVE_OMEGA, P_RADIUS


def main():
    params = DEFAULT_PARAMS
    model = params.solver.model_name
    output = Path(__file__).resolve().parents[1] / "generated" / model
    ocp = json.loads((output / f"acados_ocp_{model}.json").read_text())
    stale = []
    if ocp["parameter_values"][P_RADIUS] != params.geometry.wheel_d_radius:
        stale.append("wheel radius")
    stage, terminal = cost_weight_diagonals(params)
    for name, weights in (("W_0", stage), ("W", stage), ("W_e", terminal)):
        diagonal = np.diag(ocp["cost"][name])
        if not np.allclose(diagonal[DRIVE_OMEGA], weights[DRIVE_OMEGA], rtol=1e-10, atol=0):
            stale.append(name)

    # CasADi emits the yaw row of the pseudoinverse as floating-point literals.
    # Check both functions, since residual and linearization are separate files.
    yaw = KinematicModel(params).J_wheel_to_body[2]
    for suffix in ("fun", "fun_jac"):
        path = output / f"{model}_model" / f"{model}_dyn_disc_phi_{suffix}.c"
        constants = np.array([float(s) for s in re.findall(
            r"[+-]?\d+\.\d+(?:[Ee][+-]?\d+)?", path.read_text())])
        if not all(np.any(np.isclose(np.abs(constants), abs(w), rtol=1e-10, atol=0)) for w in yaw):
            stale.append(path.name)
    if stale:
        raise SystemExit("Regenerate acados C and JSON with model/acados_codegen.py. "
                         "Geometry mismatch in " + ", ".join(stale))
    print("acados geometry matches", params.geometry.xy_tuple, "radius", params.geometry.wheel_d_radius)


if __name__ == "__main__":
    main()
