#!/usr/bin/env python3
"""Linear coupled-winding study, RMS phasors with exp(+j*omega*t).

Two independent magnetic paths represent the two halves of a gapped sensor.
This is an explicit equivalent-circuit assumption, not FEM or a measured LVDT.
The primary has Np turns on EACH path; the secondaries have Ns turns each.
Copper and leakage are retained, including the load reflected to the primary.
No saturation, hysteresis, eddy-current loss or winding capacitance is modelled.
"""

import argparse
import cmath
import csv
from dataclasses import dataclass, replace
import math
import sys


@dataclass(frozen=True)
class Circuit:
    frequency_hz: float = 2500.0
    drive_v_rms: float = 1.0
    source_ohm: float = 1.0
    primary_ohm: float = 2.0
    secondary_ohm: float = 20.0
    primary_leak_h: float = 10e-6
    secondary_leak_h: float = 100e-6
    primary_turns_per_half: int = 62
    secondary_turns: int = 200
    gap_m: float = 100e-6
    centre_area_m2: float = math.pi * 0.003**2
    return_area_m2: float = math.pi * (0.010**2 - 0.0084**2)
    core_reluctance_fraction: float = 0.08
    amplifier_input_ohm: float = 1e6
    gain: float = 64.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        for name in ("frequency_hz", "drive_v_rms", "primary_turns_per_half", "secondary_turns",
                     "gap_m", "centre_area_m2", "return_area_m2",
                     "amplifier_input_ohm", "gain", "secondary_ohm"):
            if getattr(self, name) == 0:
                raise ValueError(f"{name} must be positive")

    def permeances(self, displacement_m):
        if not math.isfinite(displacement_m) or abs(displacement_m) >= self.gap_m:
            raise ValueError("displacement must be strictly inside +/- gap")
        mu0 = 4 * math.pi * 1e-7
        a = (1 / self.centre_area_m2 + 1 / self.return_area_m2) / mu0
        core = self.core_reluctance_fraction * a * self.gap_m
        return tuple(1 / (a * gap + core) for gap in
                     (self.gap_m - displacement_m, self.gap_m + displacement_m))


@dataclass(frozen=True)
class Response:
    primary_a: complex
    secondary_1_a: complex
    secondary_2_a: complex
    midpoint_v: complex
    open_1_v: complex
    open_2_v: complex
    open_primary_a: complex
    peak_core_t: float


def solve(circuit, displacement_m, polarity):
    """polarity=+1: induced voltages M->R agree; -1: they oppose.

    R joins the outer ends, M is the winding junction, Rin is between M and R.
    Currents i1/i2 flow M->R, so i1+i2+V/Rin=0. The primary is voltage driven.
    Independent magnetic paths mean M12=0; this must be replaced by a measured
    or field-derived full inductance matrix for a quantitative real sensor.
    """
    if polarity not in (-1, 1):
        raise ValueError("polarity must be -1 or +1")
    p1, p2 = circuit.permeances(displacement_m)
    np, ns = circuit.primary_turns_per_half, circuit.secondary_turns
    jw = 2j * math.pi * circuit.frequency_hz
    zp = circuit.source_ohm + circuit.primary_ohm + jw * (
        np**2 * (p1 + p2) + circuit.primary_leak_h)
    z1 = circuit.secondary_ohm + jw * (ns**2 * p1 + circuit.secondary_leak_h)
    z2 = circuit.secondary_ohm + jw * (ns**2 * p2 + circuit.secondary_leak_h)
    m1, m2 = jw * np * ns * p1, jw * polarity * np * ns * p2
    # Eliminate secondary currents from the two winding equations and KCL.
    transfer = (m1 / z1 + m2 / z2) / (
        1 / z1 + 1 / z2 + 1 / circuit.amplifier_input_ohm)
    z_loaded = zp + m1 * (transfer - m1) / z1 + m2 * (transfer - m2) / z2
    ip = circuit.drive_v_rms / z_loaded
    voltage = transfer * ip
    i1, i2 = (voltage - m1 * ip) / z1, (voltage - m2 * ip) / z2
    open_ip = circuit.drive_v_rms / zp
    flux1 = p1 * (np * ip + ns * i1)
    flux2 = p2 * (np * ip + polarity * ns * i2)
    peak_b = math.sqrt(2) * max(abs(flux1), abs(flux2)) / circuit.centre_area_m2
    return Response(ip, i1, i2, voltage, m1 * open_ip, m2 * open_ip, open_ip, peak_b)


def rows(circuit):
    for polarity in (-1, 1):
        for fraction in (-0.25, -0.1, 0.0, 0.1, 0.25):
            x = fraction * circuit.gap_m
            result = solve(circuit, x, polarity)
            open_a, open_b = abs(result.open_1_v), abs(result.open_2_v)
            yield {
                "polarity": polarity, "x_um": x * 1e6,
                "open_ratio_b_minus_a": (open_b - open_a) / (open_b + open_a),
                "open_primary_ma": abs(result.open_primary_a) * 1e3,
                "loaded_primary_ma": abs(result.primary_a) * 1e3,
                "secondary_1_ma": abs(result.secondary_1_a) * 1e3,
                "secondary_2_ma": abs(result.secondary_2_a) * 1e3,
                "midpoint_real_mv": result.midpoint_v.real * 1e3,
                "midpoint_imag_mv": result.midpoint_v.imag * 1e3,
                "midpoint_phase_deg": (math.degrees(cmath.phase(result.midpoint_v))
                                       if abs(result.midpoint_v) > 1e-12 else "undefined"),
                "amplified_peak_v": abs(result.midpoint_v) * circuit.gain * math.sqrt(2),
                "fits_ideal_3v3_adc_at_1v65_bias": (
                    abs(result.midpoint_v) * circuit.gain * math.sqrt(2) < 1.65),
                "core_peak_t": result.peak_core_t,
            }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frequency-hz", type=float, default=2500)
    parser.add_argument("--drive-v-rms", type=float, default=1)
    parser.add_argument("--secondary-ohm", type=float, default=20)
    parser.add_argument("--gain", type=float, default=64)
    args = parser.parse_args()
    try:
        circuit = replace(Circuit(), **vars(args))
    except ValueError as error:
        parser.error(str(error))
    output = iter(rows(circuit))
    first = next(output)
    writer = csv.DictWriter(sys.stdout, fieldnames=first.keys())
    writer.writeheader()
    writer.writerow(first)
    writer.writerows(output)


if __name__ == "__main__":
    main()
