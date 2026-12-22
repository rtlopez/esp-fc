#!/usr/bin/env python3
"""Scenario parser tests, run: python3 -m unittest discover -s tools/python -p 'test_*.py'"""

import unittest
from pathlib import Path

from espfc_sim.scenario import ScenarioError, load_scenario, parse_scenario

DEFAULT_SCENARIO = Path(__file__).resolve().parents[3] / "sim" / "scenarios" / "hover.fly"

ROLL, PITCH, THR, YAW, ARM, ANGLE = range(6)


def legacy_channels(t, liftoff=1410):
    ch = [1500, 1500, 1000, 1500] + [1000] * 12
    if t > 4.0:
        ch[ARM] = 2000
        ch[ANGLE] = 1500
    if t > 5.0:
        ch[THR] = min(liftoff, 1000 + int((t - 5.0) * 250))
    if t > 7.0:
        ch[YAW] = 1550
    if t > 10.0:
        ch[THR] = 1390
    if t > 15.0:
        ch[YAW] = 1500
        ch[THR] = 1000
    return ch


class ScenarioTest(unittest.TestCase):
    def test_initial_state_and_duration(self):
        s = parse_scenario("2\n3")
        self.assertEqual(s.duration, 5)
        self.assertEqual(s.channels(1), [1500, 1500, 1000, 1500] + [1000] * 12)

    def test_step_and_hold(self):
        s = parse_scenario("1\n1 arm=hi angle=mid\n1 thr=1200")
        self.assertEqual(s.channels(0.5)[ARM], 1000)
        self.assertEqual(s.channels(1.5)[ARM], 2000)
        self.assertEqual(s.channels(1.5)[ANGLE], 1500)
        self.assertEqual(s.channels(2.5)[ARM], 2000)
        self.assertEqual(s.channels(2.5)[THR], 1200)

    def test_linear_transition(self):
        s = parse_scenario("2 thr=1500~1\n2")
        self.assertEqual(s.channels(0)[THR], 1000)
        self.assertEqual(s.channels(0.5)[THR], 1250)
        self.assertEqual(s.channels(1.5)[THR], 1500)
        self.assertEqual(s.channels(3)[THR], 1500)

    def test_smooth_transition(self):
        s = parse_scenario("1 thr=2000~smooth:1")
        self.assertEqual(s.channels(0.5)[THR], 1500)
        self.assertLess(s.channels(0.1)[THR], 1100)

    def test_transition_starts_from_previous_value(self):
        s = parse_scenario("1 thr=1400\n1 thr=1000~1")
        self.assertEqual(s.channels(1.5)[THR], 1200)

    def test_aliases(self):
        s = parse_scenario("1 aux1=hi aux2=mid ch7=1100 roll=lo")
        ch = s.channels(0.5)
        self.assertEqual((ch[ARM], ch[ANGLE], ch[6], ch[ROLL]), (2000, 1500, 1100, 1000))

    def test_comments_and_blank_lines(self):
        s = parse_scenario("# header\n\n1 thr=hi # up\n   \n")
        self.assertEqual(len(s.stages), 1)

    def test_errors(self):
        for text, fragment in [
            ("", "empty"),
            ("0", "duration"),
            ("x", "duration"),
            ("1 foo=1500", "invalid channel"),
            ("1 thr", "invalid channel"),
            ("1 thr=900", "out of range"),
            ("1 thr=abc", "invalid value"),
            ("1 thr=1100 arm=hi thr=1200", "twice"),
            ("1 arm=hi aux1=lo", "twice"),
            ("1 thr=1100~2", "longer"),
            ("1 thr=1100~foo:1", "unknown transition"),
            ("1 thr=1100~0", "positive"),
            ("1 thr=1100~x", "invalid transition"),
        ]:
            with self.subTest(text=text), self.assertRaisesRegex(ScenarioError, fragment):
                parse_scenario(text)

    def test_error_has_line_number(self):
        with self.assertRaisesRegex(ScenarioError, "line 2"):
            parse_scenario("1\n1 bad=1")

    def test_default_scenario_matches_legacy_flight(self):
        s = load_scenario(DEFAULT_SCENARIO)
        self.assertEqual(s.duration, 20)
        t = 0.0
        while t < 20.0:
            if abs(t % 1.0) > 1e-9:  # skip stage edges, legacy used strict '>'
                got, want = s.channels(t), legacy_channels(t)
                self.assertLessEqual(abs(got[THR] - want[THR]), 1, f"t={t}")  # legacy truncated the ramp
                got[THR] = want[THR] = 0
                self.assertEqual(got, want, f"t={t}")
            t += 0.05


if __name__ == "__main__":
    unittest.main()
