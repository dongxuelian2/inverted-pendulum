import json
import unittest
import xml.etree.ElementTree as xml

import numpy as np
from numpy.testing import assert_allclose
from scipy.integrate import solve_ivp

from control import Controller, height_profile
from experiment import (BALANCE_STEP, ROOT, SCENARIOS, balance_time, constraint_peaks,
                        energy_residual, limit_values, metrics, radial_release, references, simulate)
from model import DOWN, LIMITS, MODES, NO_SPRING, UP, rhs


class Experiments(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stored = references()
        cls.runs = {}
        for scene in SCENARIOS:
            group = "work" if scene == "work" else "fast"
            cls.runs[scene] = {mode: simulate(mode, cls.stored[group][mode], scene) for mode in MODES}

    def test_nominal_swing_reaches_common_endpoints_and_preserves_energy(self):
        for scene in ("fast", "work"):
            for mode, run in self.runs[scene].items():
                with self.subTest(scene=scene, mode=mode):
                    assert_allclose(run.states[0], DOWN, atol=1e-12)
                    assert_allclose(run.states[run.arrival_index], UP, atol=2e-5)
                    assert_allclose(run.states[-1], UP, atol=1e-5)
                    self.assertIsNotNone(balance_time(run))
                    self.assertLess(np.max(constraint_peaks(run) / limit_values()), .98)
                    self.assertLess(energy_residual(run), 1e-7)

    def test_common_deadline_counts_both_motor_channels(self):
        values = {mode: metrics(run) for mode, run in self.runs["work"].items()}
        for value in values.values():
            self.assertAlmostEqual(value["time"], 2.5)
        active = values["active"]
        self.assertGreater(active["work"][1], 1.)
        self.assertLess(sum(active["work"]), .82 * sum(values["fixed"]["work"]))
        self.assertLess(self.runs["fast"]["active"].arrival,
                        .9 * self.runs["fast"]["fixed"].arrival)

    def test_swing_impulse_tvlqr_and_hardware_limits(self):
        for mode, run in self.runs["disturbed"].items():
            with self.subTest(mode=mode):
                self.assertEqual(len(run.events), 1)
                self.assertLessEqual(balance_time(run), run.arrival + .06)
                self.assertLess(np.max(constraint_peaks(run) / limit_values()), 1 + 1e-12)
                self.assertLess(energy_residual(run), 1e-5)
                assert_allclose(run.states[-1], UP, atol=.005)
                feedforward = simulate(mode, self.stored["fast"][mode], "disturbed", feedback=False)
                self.assertIsNone(balance_time(feedforward))

    def test_height_tracking_and_balancing_after_impulse(self):
        run = self.runs["height"]["active"]
        data = metrics(run)
        assert_allclose(data["radius_range"], [-.11, .12], atol=.0005)
        self.assertLess(data["tail_angle_deg"], 1.1)
        self.assertGreater(data["work_after_swing"][1], 1.)
        self.assertLess(data["constraint_ratio"], .98)
        assert_allclose(run.states[-1], UP, atol=.001)
        for time, target in ((.40, 0.), (1.05, .12), (2.34, -.11), (3.50, 0.)):
            assert_allclose(height_profile(time), [target, 0., 0.], atol=1e-12)

    def test_fine_step_and_independent_integrator(self):
        for mode in MODES:
            reference = self.stored["fast"][mode]
            nominal = self.runs["fast"][mode]
            refined = simulate(mode, reference, "fast", subdivisions=20)
            assert_allclose(nominal.work[nominal.arrival_index], refined.work[refined.arrival_index],
                            atol=3e-5)
            h = reference["duration"] / len(reference["forces"])
            state = DOWN.copy()
            for force in reference["forces"]:
                solution = solve_ivp(lambda _, z: rhs(z, force, mode), (0, h), state,
                                     method="DOP853", rtol=1e-12, atol=1e-13)
                self.assertTrue(solution.success)
                state = solution.y[:, -1]
            assert_allclose(state, UP, atol=4e-5)

    def test_locally_stable_upright_sampled_controller(self):
        for mode in MODES:
            reference = self.stored["fast"][mode]
            controller = Controller(mode, reference["duration"], reference["forces"])
            for height, gain in zip(controller.height_grid, controller.balance):
                state = UP.copy()
                state[2] = height
                a, b = controller.linearize(state, [0., controller.p.stiffness * height], BALANCE_STEP)
                self.assertLess(np.abs(np.linalg.eigvals(a - b @ gain)).max(), 1.)

    def test_ablation_and_passive_return(self):
        for scene in ("fast", "work"):
            run = simulate("active", self.stored["ablation"][scene], scene, p=NO_SPRING)
            assert_allclose(run.states[run.arrival_index], UP, atol=2e-5)
            self.assertLess(np.max(constraint_peaks(run) / limit_values()), .98)
            self.assertLess(energy_residual(run), 1e-7)
            self.assertTrue(np.all(np.array(run.energy)[:, 2] == 0))
        spring = radial_release()
        self.assertLess(spring["settles"], 10.)
        self.assertLess(spring["peak_radial_speed"], LIMITS.radial_speed)
        self.assertIsNone(radial_release(NO_SPRING)["settles"])

    def test_exported_trajectories_and_svg(self):
        data_text = (ROOT / "web" / "trajectory-data.js").read_text()
        data = json.loads(data_text.split(" = ", 1)[1].removesuffix(";\n"))
        self.assertEqual(tuple(data["scenes"]), SCENARIOS)
        for scene, runs in self.runs.items():
            for mode, run in runs.items():
                track = data["scenes"][scene][mode]
                self.assertAlmostEqual(track["arrival"], run.arrival, places=5)
                rows = np.asarray(track["rows"])
                self.assertTrue(np.all(np.diff(rows[:, 0]) > 0))
                arr = np.searchsorted(rows[:, 0], track["arrival"])
                assert_allclose(rows[arr, 1:4], run.states[run.arrival_index][:3], atol=1e-6)
                assert_allclose(rows[-1, 10:12], run.work[-1][3:5], atol=1e-6)
        tree = xml.parse(ROOT / "animation.svg")
        animations = tree.findall(".//{http://www.w3.org/2000/svg}animateTransform")
        self.assertEqual(len(animations), 6)
        self.assertTrue(all(anim.get("repeatCount") == "indefinite" for anim in animations))


if __name__ == "__main__":
    unittest.main()
