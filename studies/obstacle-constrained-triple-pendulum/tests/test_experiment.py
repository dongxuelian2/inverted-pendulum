import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from triple_pendulum.control import Nominal, rollout
from triple_pendulum.experiment import PRESETS, Request, payload, solve_experiment
from triple_pendulum.geometry import SCENES
from triple_pendulum.model import DOWN, Plant
from triple_pendulum.optimize import Transcription


class ExperimentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = {scene: solve_experiment(Request(scene=scene)) for scene in PRESETS}

    def test_default_scenes_with_balance_impulse(self):
        for key, (plant, scene, plan, run, defect, _, _) in self.results.items():
            with self.subTest(scene=key):
                self.assertTrue(run.certified)
                self.assertTrue(run.settled)
                np.testing.assert_array_equal(run.state[0], DOWN)
                self.assertLess(np.max(defect[:3]), 4e-5)
                self.assertLess(np.max(defect[3:]), .0012)
                self.assertLess(plan.defect, 2e-6)
                self.assertGreater(run.lower[0], .0003)
                self.assertLessEqual(np.max(np.abs(run.torque)), scene.torque_max)
                self.assertGreater(run.kick_time, run.switch_time)
                index = np.flatnonzero(np.isclose(run.time, run.kick_time, atol=1e-10))
                self.assertGreater(np.linalg.norm(np.diff(run.state[index, 3:], axis=0)), .15)
                self.assertEqual(payload(Request(scene=key), self.results[key])["status"], "passed")

    def test_swing_impulse_and_controller_comparison(self):
        plant, scene, plan, *_ = self.results["slalom"]
        nominal = Nominal(plant, plan)
        for mode in ("nonlinear", "tvlqr", "feedforward"):
            with self.subTest(mode=mode):
                run = rollout(plant, scene, plan, kick=.003, kick_phase="swing",
                              nominal=nominal, mode=mode)
                self.assertLessEqual(np.max(np.abs(run.torque)), scene.torque_max)
                if mode == "feedforward":
                    self.assertFalse(run.certified and run.settled)
                else:
                    self.assertTrue(run.certified and run.settled)
                    self.assertLess(run.kick_time, run.switch_time)

    def test_adaptive_tolerance_refinement(self):
        plant, scene, plan, primary, *_ = self.results["slalom"]
        refined = rollout(plant, scene, plan, kick=.003, mode="nonlinear", tolerance=2e-11)
        self.assertTrue(refined.certified and refined.settled)
        np.testing.assert_allclose(primary.state, refined.state, atol=1e-6, rtol=1e-7)

    def test_adjusted_parameters_are_resolved(self):
        request = Request(scene="slalom", duration=2.45, obstacles=1.04, method="shooting",
                          controller="tvlqr", kick_phase="swing")
        _, scene, plan, run, *_ = solve_experiment(request)
        self.assertAlmostEqual(scene.disks[0][2], SCENES["slalom"].disks[0][2] * 1.04)
        self.assertAlmostEqual(plan.time[-1], 2.45)
        self.assertTrue(run.certified and run.settled)

    def test_collocation_transcription_resolves_same_task(self):
        request = Request(scene="slalom", method="collocation")
        _, _, plan, run, *_ = solve_experiment(request)
        self.assertEqual(plan.method, "collocation")
        self.assertTrue(run.certified and run.settled)

    def test_analytic_start_and_obstacle_continuation(self):
        request = Request(scene="slalom", cold=True, direction="positive")
        _, _, _, run, *_ = solve_experiment(request)
        self.assertTrue(run.certified and run.settled)


class SolverInputTests(unittest.TestCase):
    def test_reject_malformed_settings(self):
        for bad in (dict(torque=True), dict(duration=float("inf")), dict(scene=[]),
                    dict(cold="yes"), dict(obstacles=.3), dict(kick=-.1)):
            with self.subTest(fields=bad), self.assertRaises(ValueError):
                Request(**bad)

    def test_auto_direction_retries_after_failed_feedback(self):
        plan = SimpleNamespace(defect=0., slack=0.)
        failed = SimpleNamespace(certified=False, settled=False)
        passed = SimpleNamespace(certified=True, settled=True)
        with (patch("triple_pendulum.experiment.load_seed", return_value=None),
              patch("triple_pendulum.experiment.design",
                    return_value=(plan, None, 1)) as design_mock,
              patch("triple_pendulum.experiment.Nominal",
                    return_value=SimpleNamespace(error=np.zeros(6))),
              patch("triple_pendulum.experiment.rollout",
                    side_effect=[failed, passed])):
            result = solve_experiment(Request(scene="slalom"))
        self.assertIs(result[3], passed)
        self.assertEqual([call.args[2] for call in design_mock.call_args_list], [1, -1])
        self.assertEqual(len(result[5]), 2)

    def test_auto_direction_preserves_failed_rollout_for_diagnosis(self):
        plan = SimpleNamespace(defect=0., slack=0.)
        failed = SimpleNamespace(certified=False, settled=False)
        with (patch("triple_pendulum.experiment.load_seed", return_value=None),
              patch("triple_pendulum.experiment.design",
                    return_value=(plan, None, 1)) as design_mock,
              patch("triple_pendulum.experiment.Nominal",
                    return_value=SimpleNamespace(error=np.zeros(6))),
              patch("triple_pendulum.experiment.rollout", return_value=failed)):
            result = solve_experiment(Request(scene="slalom"))
        self.assertIs(result[3], failed)
        self.assertEqual(design_mock.call_count, 2)

    def test_assembled_derivatives(self):
        rng = np.random.default_rng(43)
        for method in ("collocation", "shooting"):
            with self.subTest(method=method):
                problem = Transcription(Plant(), SCENES["slalom"], 11, 1, method)
                z = problem.guess(1, 1) + rng.normal(0, .04, 84)
                delta = rng.normal(size=z.size)
                a = problem.evaluate(z + 1e-6 * delta)
                b = problem.evaluate(z - 1e-6 * delta)
                for jacobian, left, right in zip((problem.defect_jac, problem.path_jac), a, b):
                    np.testing.assert_allclose(jacobian(z) @ delta, (left - right) / 2e-6,
                                               rtol=1e-5, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
