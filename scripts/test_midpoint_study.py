import math
import unittest
from dataclasses import replace

from midpoint_study import Circuit, solve


class MidpointTests(unittest.TestCase):
    def test_kirchhoff_and_power_balance(self):
        cases = 0
        for frequency in (1000, 2500, 20000):
            for polarity in (-1, 1):
                for fraction in (-0.25, 0, 0.25):
                    for rin in (1000, 1e6):
                        c = replace(Circuit(), frequency_hz=frequency, amplifier_input_ohm=rin)
                        r = solve(c, fraction * c.gap_m, polarity)
                        self.assertLess(abs(r.secondary_1_a + r.secondary_2_a + r.midpoint_v / rin), 1e-12)
                        p1, p2 = c.permeances(fraction * c.gap_m)
                        jw = 2j * math.pi * frequency
                        np, ns = c.primary_turns_per_half, c.secondary_turns
                        primary_voltage = (
                            (c.source_ohm + c.primary_ohm + jw * (
                                np**2 * (p1 + p2) + c.primary_leak_h)) * r.primary_a
                            + jw * np * ns * (p1 * r.secondary_1_a + polarity * p2 * r.secondary_2_a))
                        self.assertLess(abs(primary_voltage - c.drive_v_rms), 1e-12)
                        for p, sign, current in ((p1, 1, r.secondary_1_a), (p2, polarity, r.secondary_2_a)):
                            v = ((c.secondary_ohm + jw * (ns**2 * p + c.secondary_leak_h)) * current
                                 + jw * sign * np * ns * p * r.primary_a)
                            self.assertLess(abs(v - r.midpoint_v), 1e-12)
                        copper = ((c.source_ohm + c.primary_ohm) * abs(r.primary_a)**2
                                  + c.secondary_ohm * (abs(r.secondary_1_a)**2 + abs(r.secondary_2_a)**2))
                        input_w = (c.drive_v_rms * r.primary_a.conjugate()).real
                        self.assertAlmostEqual(input_w, copper + abs(r.midpoint_v)**2 / rin, delta=1e-12)
                        cases += 1
        self.assertEqual(cases, 36)

    def test_opposing_connection_has_null_and_signed_mirror_response(self):
        c = Circuit()
        self.assertLess(abs(solve(c, 0, -1).midpoint_v), 1e-12)
        left, right = solve(c, -10e-6, -1), solve(c, 10e-6, -1)
        self.assertGreater(abs(left.midpoint_v), 1e-6)
        self.assertLess(abs(left.midpoint_v + right.midpoint_v), 1e-12)
        self.assertLess(abs(left.primary_a - right.primary_a), 1e-12)

    def test_agreeing_connection_is_not_a_zero_centred_difference(self):
        c = Circuit()
        self.assertGreater(abs(solve(c, 0, 1).midpoint_v), 0.1)
        left, right = solve(c, -10e-6, 1), solve(c, 10e-6, 1)
        self.assertLess(abs(left.midpoint_v - right.midpoint_v), 1e-12)

    def test_primary_backreaction_is_not_an_open_circuit_subtraction(self):
        c = Circuit()
        r = solve(c, 10e-6, -1)
        self.assertGreater(abs(r.primary_a), 2 * abs(r.open_primary_a))
        open_difference = r.open_1_v + r.open_2_v
        self.assertGreater(abs(open_difference - r.midpoint_v), abs(r.midpoint_v))

    def test_linear_scaling_of_drive_and_currents(self):
        c = Circuit()
        a, b = solve(c, 10e-6, -1), solve(replace(c, drive_v_rms=0.1), 10e-6, -1)
        self.assertLess(abs(b.midpoint_v - 0.1 * a.midpoint_v), 1e-12)
        self.assertLess(abs(b.primary_a - 0.1 * a.primary_a), 1e-12)
        self.assertAlmostEqual(b.peak_core_t, 0.1 * a.peak_core_t, delta=1e-12)

    def test_rejects_invalid_domains(self):
        for field in ("frequency_hz", "drive_v_rms", "gain", "amplifier_input_ohm"):
            for value in (float("nan"), float("inf"), -1, 0):
                with self.assertRaises(ValueError):
                    replace(Circuit(), **{field: value})
        for x in (float("nan"), float("inf"), -100e-6, 100e-6):
            with self.assertRaises(ValueError):
                solve(Circuit(), x, -1)


if __name__ == "__main__":
    unittest.main()
