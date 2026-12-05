"""Tests for the fitting tool's feature extraction and search. No simulation
or board needed."""

import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fit  # noqa: E402


def sine(period, amplitude, seconds=30.0, rate=50.0, offset=0.0):
    times = [i / rate for i in range(int(seconds * rate))]
    return times, [offset + amplitude * math.sin(2 * math.pi * t / period) for t in times]


class Swing(unittest.TestCase):
    def test_is_close_to_the_amplitude_of_a_sine(self):
        _, values = sine(1.3, 0.8)
        self.assertAlmostEqual(fit.swing(values), 0.8, delta=0.02)

    def test_ignores_an_offset_and_a_few_outliers(self):
        _, values = sine(1.3, 0.8, offset=0.5)
        values[100] = 40.0
        values[200] = -40.0
        self.assertAlmostEqual(fit.swing(values), 0.8, delta=0.02)


class Period(unittest.TestCase):
    def test_finds_the_period_of_a_sine(self):
        for period in (0.8, 1.32, 3.0):
            times, values = sine(period, 1.0)
            self.assertAlmostEqual(fit.period(times, values), period, delta=0.03)

    def test_is_not_fooled_by_an_offset(self):
        times, values = sine(1.32, 1.0, offset=5.0)
        self.assertAlmostEqual(fit.period(times, values), 1.32, delta=0.03)

    def test_reports_none_for_a_constant_or_too_short_signal(self):
        self.assertTrue(math.isnan(fit.period([0.0, 0.02, 0.04], [1.0, 1.0, 1.0])))
        times = [i / 50.0 for i in range(500)]
        self.assertTrue(math.isnan(fit.period(times, [2.0] * 500)))


class TapFeatures(unittest.TestCase):
    def rows(self, sign):
        """Tilt rises to 8 deg at 0.5 s, crosses upright at 1.1 s, overshoots
        to 2 deg the other way at 1.4 s. Wheel speed and drive peak before the
        tilt does."""
        rows = []
        for i in range(150):
            t = i / 50.0
            if t <= 0.5:
                tilt = 8.0 * t / 0.5
            elif t <= 1.1:
                tilt = 8.0 * (1.1 - t) / 0.6
            elif t <= 1.4:
                tilt = -2.0 * (t - 1.1) / 0.3
            else:
                tilt = -2.0 * max(0.0, 1.0 - (t - 1.4) / 0.5)
            wheel = -6.0 if 0.2 <= t <= 0.4 else -1.0
            drive = -3.5 if 0.1 <= t <= 0.3 else 0.5
            rows.append((10.0 + t, sign * tilt, sign * wheel, sign * drive))
        return rows

    def check(self, sign):
        features = fit.tap_features(self.rows(sign), "tap")
        self.assertAlmostEqual(features["tap peak tilt, deg"], sign * 8.0, delta=0.01)
        self.assertAlmostEqual(features["tap peak to upright, s"], 0.6, delta=0.03)
        self.assertAlmostEqual(features["tap overshoot, deg"], 2.0, delta=0.05)
        self.assertAlmostEqual(features["tap peak wheel speed, rad/s"], 6.0, delta=0.01)
        self.assertAlmostEqual(features["tap peak drive, V"], 3.5, delta=0.01)

    def test_forward_tip(self):
        self.check(1.0)

    def test_backward_tip_gives_the_same_magnitudes(self):
        self.check(-1.0)

    def test_no_return_to_upright_is_reported_as_missing(self):
        rows = [(i / 50.0, 5.0 + i * 0.01, 0.0, 0.0) for i in range(100)]
        features = fit.tap_features(rows, "tap")
        self.assertTrue(math.isnan(features["tap peak to upright, s"]))
        self.assertTrue(math.isnan(features["tap overshoot, deg"]))


class Cost(unittest.TestCase):
    ROBOT = {"rock period, s": 2.0, "tap 1 peak tilt, deg": -9.0, "tap 1 overshoot, deg": 2.0}

    def test_is_zero_for_a_perfect_match(self):
        self.assertEqual(fit.cost(dict(self.ROBOT), self.ROBOT), 0.0)

    def test_sums_squared_relative_errors_and_skips_tap_peaks(self):
        sim = {"rock period, s": 3.0, "tap 1 peak tilt, deg": 0.0, "tap 1 overshoot, deg": 1.0}
        self.assertAlmostEqual(fit.cost(sim, self.ROBOT), 0.5 ** 2 + 0.5 ** 2)

    def test_leaves_out_ignored_features(self):
        sim = {"rock period, s": 3.0, "tap 1 peak tilt, deg": 0.0, "tap 1 overshoot, deg": 1.0}
        self.assertAlmostEqual(fit.cost(sim, self.ROBOT, ignore=("period",)), 0.5 ** 2)

    def test_penalises_a_missing_feature_and_a_fall(self):
        sim = dict(self.ROBOT, **{"rock period, s": math.nan})
        self.assertEqual(fit.cost(sim, self.ROBOT), 4.0)
        self.assertEqual(fit.cost(None, self.ROBOT), fit.FELL)


class Search(unittest.TestCase):
    def test_nelder_mead_finds_the_minimum_of_a_bowl(self):
        point, value = fit.nelder_mead(
            lambda p: (p[0] - 1.5) ** 2 + 3 * (p[1] + 0.5) ** 2 + 0.2, [0.0, 0.0],
            iterations=300, tolerance=1e-10)
        self.assertAlmostEqual(point[0], 1.5, delta=0.01)
        self.assertAlmostEqual(point[1], -0.5, delta=0.01)
        self.assertAlmostEqual(value, 0.2, delta=1e-4)

    def test_parameters_are_clamped_to_their_ranges(self):
        low = fit.to_params([-50.0] * len(fit.SEARCH))
        high = fit.to_params([50.0] * len(fit.SEARCH))
        for name, (_, lowest, highest) in fit.SEARCH.items():
            self.assertEqual(low[name], lowest)
            self.assertEqual(high[name], highest)


def coasting(decel, rate, w0, seconds=1.5, rate_hz=50.0):
    """Times and angles of a free wheel obeying w' = -(decel + rate w)."""
    times, angles, angle, speed, h = [], [], 0.0, w0, 1e-4
    for i in range(int(seconds * rate_hz)):
        times.append(i / rate_hz)
        angles.append(angle)
        for _ in range(round(1 / rate_hz / h)):
            if speed > 0:
                speed = max(0.0, speed - (decel + rate * speed) * h)
            angle += speed * h
    return times, angles


class CoastDown(unittest.TestCase):
    def test_recovers_dry_and_viscous_drag(self):
        times, angles = coasting(12.0, 0.9, 18.0)
        decel, rate, w0 = fit.coast_down(times, angles)
        self.assertAlmostEqual(decel, 12.0, delta=0.2)
        self.assertAlmostEqual(rate, 0.9, delta=0.03)
        self.assertAlmostEqual(w0, 18.0, delta=0.1)


class MotorConstants(unittest.TestCase):
    def sweep(self, motor_k=0.26, tau=0.06, rate=0.9, decel=12.0, start=0.6):
        """A synthetic sweep log as read_sweep returns it: one-second steps of
        0.25 V up to 5 V, then a coast-down in standby."""
        slope = motor_k * (1 + rate * tau)
        intercept = tau * decel * motor_k
        rows, t, angle = [], 0.0, 0.0
        for step in range(1, 21):
            volts = step * 0.25
            speed = (volts - intercept) / slope if volts >= start else 0.0
            for _ in range(50):
                t += 0.02
                angle += speed * 0.02
                rows.append((t, 1, volts, (angle, angle)))
        times, angles = coasting(decel, rate, speed)
        for time, turned in zip(times[1:], angles[1:]):
            rows.append((t + time, 0, 0.0, (angle + turned, angle + turned)))
        return rows

    def test_separates_the_motor_constant_from_the_drag(self):
        result = fit.motor_constants(self.sweep(), 0)
        self.assertAlmostEqual(result["motor_k"], 0.26, delta=0.003)
        self.assertAlmostEqual(result["motor_tau"], 0.06, delta=0.002)
        self.assertAlmostEqual(result["rate"], 0.9, delta=0.03)
        self.assertEqual(result["start"], (0.5, 0.75))


class SweepEncoderCount(unittest.TestCase):
    """A sweep log's angles are scaled by the encoder count it was recorded
    with (#17): 890 edges before 2026-11-23, 576 since."""

    def write_log(self, rows):
        """The rows (as MotorConstants.sweep makes them) as a sweep CSV whose
        angles are in true units: what the firmware logs with 576 edges."""
        handle = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, newline="")
        self.addCleanup(os.unlink, handle.name)
        with handle:
            handle.write("host_s,mode,left_mv,left_mrad,right_mrad\n")
            for t, mode, volts, (left, right) in rows:
                handle.write("%.4f,%d,%d,%.1f,%.1f\n" % (t, mode, round(volts * 1000), left * 1000, right * 1000))
        return handle.name

    def test_read_sweep_scales_by_its_argument_and_defaults_to_the_old_count(self):
        path = self.write_log([(0.0, 1, 1.0, (2.0, 3.0))])
        self.assertAlmostEqual(fit.read_sweep(path, 1.0)[0][3][0], 2.0)
        self.assertAlmostEqual(fit.read_sweep(path)[0][3][1], 3.0 * fit.LOG_SCALE)

    def test_a_576_edge_log_read_at_its_count_gives_the_true_motor_constant(self):
        path = self.write_log(MotorConstants().sweep(motor_k=0.26))
        right = fit.motor_constants(fit.read_sweep(path, fit.EDGES_SCALE[576]), 1)
        wrong = fit.motor_constants(fit.read_sweep(path, fit.EDGES_SCALE[890]), 1)
        self.assertAlmostEqual(right["motor_k"], 0.26, delta=0.003)
        self.assertAlmostEqual(wrong["slope"] * fit.LOG_SCALE, right["slope"], delta=0.002)

    def test_motor_refuses_a_log_without_its_edge_count(self):
        with self.assertRaises(SystemExit) as caught:
            fit.main(["motor", "--log", "any.csv"])
        self.assertIn("--edges", str(caught.exception.code))

    def test_motor_refuses_another_count_for_the_default_log(self):
        with self.assertRaises(SystemExit) as caught:
            fit.main(["motor", "--edges", "576"])
        self.assertIn("890", str(caught.exception.code))


class StepAndShake(unittest.TestCase):
    def test_step_features(self):
        rows = [(i / 50.0, 4.0 * math.sin(i / 10.0), 10.0 + i * 0.01, -5.0 + i * 0.01, 1.0)
                for i in range(100)]
        features = fit.step_features(rows)
        self.assertAlmostEqual(features["step lean forward, deg"], 4.0, delta=0.01)
        self.assertAlmostEqual(features["step lean back, deg"], 4.0, delta=0.01)
        self.assertAlmostEqual(features["step peak wheel speed, rad/s"], 10.99, delta=0.01)
        self.assertAlmostEqual(features["step peak drive, V"], 5.0, delta=0.01)

    def test_shake_is_measured_where_it_is_strongest(self):
        """Quiet for 5 s, then a 12 Hz shake of 6 V."""
        rows = []
        for i in range(500):
            t = i / 50.0
            drive = 0.5 * math.sin(t) if t < 5 else 6.0 * math.sin(2 * math.pi * 12 * t + 0.3)
            rows.append((t, 0.0, 0.0, drive))
        features = fit.shake_features(rows)
        self.assertAlmostEqual(features["shake drive swing, V"], 6.0, delta=0.3)
        # 12 Hz sampled at 50 Hz still changes sign about 24 times a second.
        self.assertAlmostEqual(features["shake sign changes, 1/s"], 24.0, delta=1.0)


class RobotLogs(unittest.TestCase):
    def test_features_of_the_recorded_logs(self):
        """The logs in data/ are fixed, so their features are too."""
        features = fit.robot_features()
        self.assertAlmostEqual(features["rock period, s"], 1.32, delta=0.02)
        self.assertAlmostEqual(features["rock tilt swing, deg"], 0.78, delta=0.02)
        self.assertAlmostEqual(features["tap 1 peak tilt, deg"], -9.31, delta=0.01)
        self.assertAlmostEqual(features["tap 2 peak tilt, deg"], 7.75, delta=0.01)
        self.assertAlmostEqual(features["step peak wheel speed, rad/s"], 17.15, delta=0.02)
        self.assertAlmostEqual(features["shake drive swing, V"], 5.54, delta=0.02)

    def test_motor_constants_of_the_recorded_sweep(self):
        rows = fit.read_sweep(os.path.join(fit.ROOT, fit.SWEEP_LOG))
        left, right = (fit.motor_constants(rows, wheel) for wheel in (0, 1))
        self.assertEqual(left["start"], (0.5, 0.75))
        self.assertEqual(right["start"], (0.25, 0.5))
        self.assertAlmostEqual((left["motor_k"] + right["motor_k"]) / 2, 0.257, delta=0.002)
        self.assertAlmostEqual((left["motor_tau"] + right["motor_tau"]) / 2, 0.062, delta=0.002)


if __name__ == "__main__":
    unittest.main()
