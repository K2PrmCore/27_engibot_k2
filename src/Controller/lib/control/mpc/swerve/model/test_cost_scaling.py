
import sys
import unittest
from pathlib import Path

import numpy as np

GENERATOR_DIR = Path(__file__).resolve().parents[1] / "generator"
if str(GENERATOR_DIR) not in sys.path:
    sys.path.insert(0, str(GENERATOR_DIR))

from controller_core import KinematicRTICore, RawFeedback, cost_weight_diagonals
from params import A_STEER, A_DRIVE, DRIVE_OMEGA, STEER_THETA, NX_PHYS, NU_PHYS, STEER_OMEGA, DEFAULT_PARAMS


class CostScalingTest(unittest.TestCase):
    def prepare(self, vx: float):
        return KinematicRTICore(DEFAULT_PARAMS).prepare(
            RawFeedback(), np.array([vx, 0.0, 0.0]), np.array([300.0, 50.0]), 0.004)

    def test_r2_pivots_and_yaw(self):
        xy = np.array([[0.180, 0.185], [-0.180, 0.185], [-0.180, -0.185], [0.180, -0.185]])
        core = KinematicRTICore(DEFAULT_PARAMS)
        np.testing.assert_array_equal(core.model.xy, xy)
        # Pure +yaw has module velocities (-y, x) in FL, RL, RR, FR order.
        delta = np.column_stack((-xy[:, 1], xy[:, 0])).ravel()
        np.testing.assert_allclose(core.model.J_wheel_to_body @ delta, [0, 0, 1], atol=1e-14)

    def test_command_clamp(self):
        p = KinematicRTICore(DEFAULT_PARAMS).prepare(
            RawFeedback(), np.array([6.0, -7.0, 8.0]), np.array([300.0, 50.0]), 0.004)
        np.testing.assert_array_equal(p.target_velocity, [5.0, -5.0, 5.0])

    def test_only_body_velocity_is_referenced(self):
        p = self.prepare(1.0)
        self.assertEqual(p.y_ref.shape[1], 20)
        np.testing.assert_array_equal(
            p.y_ref[:, :3], np.tile([1.0, 0.0, 0.0], (p.y_ref.shape[0], 1)))
        self.assertTrue(np.all(np.isfinite(p.y_ref[:, 3:])))

    def test_critical_weight_values(self):
        w, we = cost_weight_diagonals(DEFAULT_PARAMS)
        expected = {
            0: 1.0 / 25.0,
            1: 1.0 / 25.0,
            2: 1.0 / 25.0,
        }
        self.assertEqual(len(w), 20)
        for index, value in expected.items():
            self.assertAlmostEqual(w[index], value, places=15)
        ik_wheel_limit = np.hypot(5.0 + 0.5 * 0.370 * 5.0,
                                  5.0 + 0.5 * 0.360 * 5.0) / 0.065
        np.testing.assert_allclose(w[3:7], np.full(4, 1.0 / ik_wheel_limit ** 2))
        np.testing.assert_allclose(w[7:11], np.full(4, 1.0 / (0.5 * np.pi) ** 2))
        self.assertAlmostEqual(w[11], 1.0, places=15)
        np.testing.assert_allclose(w[12:16], np.full(4, 1.0 / (10.0 / 0.006) ** 2))
        np.testing.assert_allclose(w[16:20], np.full(4, 1.0 / (5.0 / 0.02) ** 2))
        np.testing.assert_array_equal(we, w[:11])

    def test_zero_acceleration_does_not_amplify_steer_rate(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        x = np.zeros(NX_PHYS)
        x[STEER_OMEGA] = np.array([1.0, -2.0, 3.0, -4.0])
        u = np.zeros(NU_PHYS)
        dt = DEFAULT_PARAMS.solver.prediction_dt
        stepped = core.model.step(x, u, dt, np.zeros(3), np.array([292.0, 47.0]))
        np.testing.assert_allclose(stepped[STEER_THETA], dt*x[STEER_OMEGA], rtol=0, atol=1e-12)
        np.testing.assert_allclose(stepped[STEER_OMEGA], x[STEER_OMEGA], rtol=0, atol=1e-12)


    def test_wheel_nominal_torque_is_inverse_dynamics_feedforward(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        x = np.zeros(NX_PHYS)
        x[DRIVE_OMEGA] = np.array([1.0, -2.0, 3.0, -4.0])
        slope, offset = core.model.mit_torque_affine(
            x, np.zeros(NU_PHYS), np.array([4.0, -3.0, 2.0]))
        np.testing.assert_allclose(
            (slope + offset)[A_DRIVE], core.model.friction(x)[0], rtol=0.0, atol=1e-12)

    def test_rti_nominal_fractionally_shifts_previous_control_horizon(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        n = DEFAULT_PARAMS.solver.horizon_steps
        previous = np.repeat(np.arange(n, dtype=float)[:, None], NU_PHYS, axis=1)
        nominal = core.nominal_planner.build(
            np.zeros(NX_PHYS), previous, np.full(NU_PHYS, -77.0), 0.004,
            np.zeros(3), np.array([292.0, 47.0]))
        # dt_solve/prediction_dt = 0.4, so the first node interpolates 40%
        # from previous u0 toward u1; the exhausted tail holds its last value.
        np.testing.assert_allclose(nominal.u[0], np.full(NU_PHYS, 0.4), atol=1e-12)
        np.testing.assert_allclose(nominal.u[-1], np.full(NU_PHYS, n - 1.0), atol=1e-12)

    def test_rejected_plan_keeps_last_accepted_primal(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        n = DEFAULT_PARAMS.solver.horizon_steps
        previous = np.arange(n * NU_PHYS, dtype=float).reshape(n, NU_PHYS)
        core.last_accepted_plan = previous.copy()
        core.reject_plan()
        np.testing.assert_array_equal(core.last_accepted_plan, previous)

    def test_cold_start_wheel_seed_has_acceleration_units(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        n = DEFAULT_PARAMS.solver.horizon_steps
        dt = DEFAULT_PARAMS.solver.prediction_dt
        wheel_target = np.full(4, 0.01)
        nominal = core.nominal_planner.build(
            np.zeros(NX_PHYS), None, np.zeros(NU_PHYS), 0.004,
            np.zeros(3), np.array([292.0, 47.0]), wheel_target, np.zeros(4), True)
        np.testing.assert_allclose(
            nominal.u[0, A_DRIVE], 2.0 * wheel_target / (n * dt), atol=1e-12)
        for k in range(1, n):
            remaining = (n - k) * dt
            np.testing.assert_allclose(
                nominal.u[k, A_DRIVE],
                2.0 * (wheel_target - nominal.x[k, DRIVE_OMEGA]) / remaining,
                atol=1e-12)

    def test_steer_nominal_torque_contains_feedforward_once(self):
        core = KinematicRTICore(DEFAULT_PARAMS)
        x = np.zeros(NX_PHYS)
        x[STEER_OMEGA] = np.array([0.2, -0.3, 0.4, -0.5])
        u = np.zeros(NU_PHYS)
        u[A_STEER] = np.array([1.0, -2.0, 3.0, -4.0])
        slope, offset = core.model.mit_torque_affine(x, u, np.zeros(3))
        expected = (np.asarray(DEFAULT_PARAMS.dynamics.steer_eff_inertia) * u[A_STEER] +
                    core.model.friction(x)[1])
        np.testing.assert_allclose((slope + offset)[A_STEER], expected, rtol=0.0, atol=1e-12)


    def test_default_generated_paths_match_package_and_keep_overrides(self):
        from pathlib import Path
        from acados_codegen import generation_paths
        from params import P_ACCEL_SCALE, P_U_SCALE_TJ
        package = Path(__file__).resolve().parents[1]
        model = DEFAULT_PARAMS.solver.model_name
        expected_dir = package / "generated" / model
        directory, json_path = generation_paths()
        self.assertEqual(directory, expected_dir.resolve())
        self.assertEqual(json_path, (expected_dir / f"acados_ocp_{model}.json").resolve())
        self.assertEqual(Path(DEFAULT_PARAMS.solver.code_export_directory).resolve(),
                         expected_dir.resolve())
        self.assertEqual(Path(DEFAULT_PARAMS.solver.json_file).resolve(), json_path)
        override_dir, override_json = generation_paths(export_dir="/tmp/k2-mpc-path-check")
        self.assertEqual(override_dir, Path("/tmp/k2-mpc-path-check").resolve())
        self.assertEqual(override_json, override_dir / f"acados_ocp_{model}.json")
        explicit_dir, explicit_json = generation_paths(
            export_dir="/tmp/k2-mpc-path-check",
            json_file="/tmp/k2-mpc-path-check/custom.json")
        self.assertEqual(explicit_dir, Path("/tmp/k2-mpc-path-check").resolve())
        self.assertEqual(explicit_json, Path("/tmp/k2-mpc-path-check/custom.json").resolve())
        self.assertIs(P_U_SCALE_TJ, P_ACCEL_SCALE)
        self.assertEqual((P_ACCEL_SCALE.start, P_ACCEL_SCALE.stop), (38, 46))


if __name__ == "__main__":
    unittest.main()
