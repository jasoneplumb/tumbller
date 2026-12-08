"""Tests for the gain design tool's scoring. No simulation needed."""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import gains  # noqa: E402

REFERENCE = {name: 2.0 for name, _, _ in gains.TERMS}


class Variants(unittest.TestCase):
    def test_scales_parameters_and_lengthens_the_delay_by_one_period(self):
        base = {"motor_r": 8.0, "delay_steps": 0.0, "l_com": 0.03}
        self.assertEqual(gains.variant_params({}, base), {})
        self.assertEqual(gains.variant_params({"motor_r": 0.5}, base), {"motor_r": 4.0})
        self.assertEqual(gains.variant_params({"delay_steps": None}, base), {"delay_steps": 1.0})


class VariantScore(unittest.TestCase):
    def test_the_reference_scores_the_sum_of_the_weights(self):
        total = sum(weight for _, _, weight in gains.TERMS)
        self.assertAlmostEqual(gains.variant_score(dict(REFERENCE), REFERENCE), total)

    def test_each_term_counts_relative_to_the_reference(self):
        terms = dict(REFERENCE, **{"step peak drive, V": 1.0})
        drop = gains.WEIGHTS["step peak drive, V"] * 0.5
        self.assertAlmostEqual(gains.variant_score(terms, REFERENCE),
                               gains.variant_score(REFERENCE, REFERENCE) - drop)

    def test_the_shake_rate_is_a_limit_not_a_score(self):
        within = dict(REFERENCE, **{"shake rate, 1/s": 2.0 + gains.SHAKE_MARGIN})
        beyond = dict(REFERENCE, **{"shake rate, 1/s": 2.1 + gains.SHAKE_MARGIN})
        self.assertAlmostEqual(gains.variant_score(within, REFERENCE),
                               gains.variant_score(REFERENCE, REFERENCE))
        self.assertEqual(gains.variant_score(beyond, REFERENCE), gains.FAIL)

    def test_a_zero_reference_counts_against_its_floor(self):
        """The robot's gains may not overshoot at all on some variant."""
        name = "step speed overshoot, m/s"
        reference = dict(REFERENCE, **{name: 0.0})
        terms = dict(REFERENCE, **{name: 0.02})
        expected = (gains.variant_score(REFERENCE, REFERENCE) - gains.WEIGHTS[name]
                    + gains.WEIGHTS[name] * 0.02 / gains.FLOORS[name])
        self.assertAlmostEqual(gains.variant_score(terms, reference), expected)

    def test_every_scored_term_has_a_floor(self):
        for name, weight in gains.WEIGHTS.items():
            if weight > 0:
                self.assertGreater(gains.FLOORS[name], 0.0, name)

    def test_a_fall_fails(self):
        self.assertEqual(gains.variant_score(None, REFERENCE), gains.FAIL)


class Ranges(unittest.TestCase):
    def test_gains_are_clamped_to_their_ranges(self):
        low = gains.to_gains([-50.0] * len(gains.RANGES))
        for name, (lowest, _) in gains.RANGES.items():
            self.assertEqual(low[name], lowest)

    def test_the_reference_and_default_gains_are_inside_the_ranges(self):
        for table in (gains.REFERENCE, gains.DEFAULT):
            for name, value in table.items():
                low, high = gains.RANGES[name]
                self.assertTrue(low <= value <= high, name)

    def test_the_phone_height_matches_the_plant(self):
        """PHONE_HEIGHT is sim/plant.h's, which the C tests use."""
        source = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                              "sim", "plant.h")
        with open(source) as handle:
            found = re.search(r"#define PHONE_HEIGHT ([0-9.]+)", handle.read())
        self.assertIsNotNone(found)
        self.assertAlmostEqual(float(found.group(1)), gains.PHONE_HEIGHT, places=6)

    def test_phone_variants_keep_the_phone(self):
        base = {"phone_h": gains.PHONE_HEIGHT, "motor_r": 7.8, "delay_steps": 1.0,
                "backlash": 0.031}
        for label, change in gains.PHONE_VARIANTS.items():
            params = gains.variant_params(change, base)
            self.assertGreater(params["phone_h"], 0.2, label)
        self.assertAlmostEqual(
            gains.variant_params(gains.PHONE_VARIANTS["phone 2 cm lower"], base)["phone_h"], 0.22)
        self.assertNotIn("phone_h", gains.variant_params({}, {"phone_h": 0.0}))

    def test_the_defaults_match_the_firmware(self):
        """DEFAULT is what core/ctrl_pid.c sets, so `score` scores the robot."""
        source = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                              "core", "ctrl_pid.c")
        with open(source) as handle:
            text = handle.read()
        names = {"kp_tilt": "KP_TILT", "kd_tilt": "KD_TILT", "kp_vel": "KP_VEL",
                 "ki_vel": "KI_VEL"}
        for name, macro in names.items():
            found = re.search(r"params\[TB_PID_%s\] = ([0-9.]+)f;" % macro, text)
            self.assertIsNotNone(found, macro)
            self.assertAlmostEqual(float(found.group(1)), gains.DEFAULT[name], places=6)


if __name__ == "__main__":
    unittest.main()
