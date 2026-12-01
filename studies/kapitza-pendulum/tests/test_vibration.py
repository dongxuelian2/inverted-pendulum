import unittest

import numpy as np

from control import (ACCELERATION, POWER, SPEED, STROKE, TORQUE, Scenario,
                     averaged_growth, floquet, growth, simulate)
from experiment import independent_monodromy, read_waveforms
from model import Chain, Wave


class VibrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.waves = read_waveforms()

    def test_linearization_and_modal_similarity(self):
        model = Chain(3)
        support = -19.0
        def derivative(q):
            return model.acceleration(q, np.zeros(3), support, np.zeros(3))
        delta = np.eye(3) * 1e-5
        jacobian = np.column_stack([(derivative(v)-derivative(-v))/2e-5 for v in delta])
        np.testing.assert_allclose(sorted(np.linalg.eigvals(jacobian)/(9.81+support)),
                                   model.modal_rates, atol=1e-8)

    def test_independent_floquet_and_trace_identity(self):
        model = Chain(3)
        wave = self.waves["optimized"]
        rate = model.modal_rates[-1]
        ref = independent_monodromy(rate, model.damping, wave)
        coarse, fine = [floquet([rate], model.damping, wave, k)[0] for k in (48, 192)]
        self.assertLess(np.linalg.norm(fine-ref), np.linalg.norm(coarse-ref)/90)
        np.testing.assert_allclose(fine, ref, atol=1e-5)
        self.assertAlmostEqual(np.linalg.det(ref), np.exp(-model.damping/wave.frequency), places=10)

    def test_common_band_and_finite_frequency_failure_of_averaging(self):
        model = Chain(3)
        for links in (1, 2, 3):
            chain = Chain(links)
            self.assertLess(max(growth(chain.modal_rates, chain.damping, self.waves["optimized"])), -.19)
        false_positive = Wave(7., .075)
        self.assertLess(max(averaged_growth(model.modal_rates, model.damping, false_positive)), 0.)
        self.assertGreater(max(growth(model.modal_rates, model.damping, false_positive)), 1.)
        self.assertGreater(max(growth(model.modal_rates, model.damping, self.waves["unstable"])), 1.)

    def test_nonlinear_budget_and_independent_integration(self):
        model = Chain(3)
        wave = self.waves["optimized"]
        scenario = Scenario(kick_time=2.5, launch=True, assist=True)
        default = simulate(model, wave, scenario, duration=6.)
        second = simulate(model, wave, scenario, duration=6., method="RK45")
        np.testing.assert_allclose(default["angles"], second["angles"], atol=1e-5)
        np.testing.assert_allclose(default["absolute_work"], second["absolute_work"], atol=4e-3)
        self.assertLess(max(abs(default["balance_residual"])), 2e-6)
        self.assertLess(np.max(abs(default["angles"][-1])), .08)
        self.assertLess(np.max(abs(default["power"][:, 0])), POWER)
        self.assertTrue(np.all(np.max(abs(default["support"]), axis=0) < [STROKE, SPEED, ACCELERATION]))
        self.assertLess(np.max(abs(default["torque"])), TORQUE)

    def test_vibration_only_kick_recovery(self):
        run = simulate(Chain(3), self.waves["optimized"], Scenario())
        self.assertLess(np.max(abs(run["angles"][-1])), .10)
        self.assertLess(np.max(abs(run["angles"])), .7)
        np.testing.assert_array_equal(run["torque"], 0.)
