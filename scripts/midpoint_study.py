#!/usr/bin/env python3
"""Linear coupled-winding study, RMS phasors with exp(+j*omega*t).

Two local magnetic paths and an optional shared path form a passive matrix.
This is an illustrative equivalent circuit, not FEM or a measured LVDT.
The local paths link Np primary turns each; the common path links 2*Np.
Each secondary has Ns turns.
Copper and leakage are retained, including the load reflected to the primary.
No saturation, hysteresis, eddy-current loss or winding capacitance is modelled.
"""

import argparse
import cmath
import csv
from dataclasses import dataclass, replace
import math
import sys

from coupled_circuit import Inductance, Network, Solution, solve_network


@dataclass(frozen=True)
class Circuit:
    frequency_hz: float = 2500.0
    drive_v_rms: float = 1.0
    source_ohm: float = 1.0
    source_reactance_ohm: float = 0.0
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
    shared_permeance_fraction: float = 0.2
    amplifier_input_ohm: float = 1e6
    separate_input_ohm: float = 1e6
    gain: float = 64.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or (value < 0 and name != "source_reactance_ohm"):
                raise ValueError(f"{name} must be finite and nonnegative")
        for name in ("frequency_hz", "drive_v_rms", "primary_turns_per_half", "secondary_turns",
                     "gap_m", "centre_area_m2", "return_area_m2",
                     "amplifier_input_ohm", "separate_input_ohm", "gain", "secondary_ohm"):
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

    def magnetic_paths(self, displacement_m):
        p1, p2 = self.permeances(displacement_m)
        # A symmetric illustrative shared path, not an identified real geometry.
        pc = self.shared_permeance_fraction * 2*p1*p2 / (p1+p2)
        return p1, p2, pc

    def network(self, displacement_m, polarity):
        if polarity not in (-1, 1):
            raise ValueError("polarity must be -1 or +1")
        p1, p2, pc = self.magnetic_paths(displacement_m)
        np, ns = self.primary_turns_per_half, self.secondary_turns
        # L = sum(P_k * n_k n_k^T) + diagonal leakage is PSD by construction.
        # n1=(Np,Ns,0), n2=(Np,0,Ns), nc=(2Np,Ns,Ns).
        matrix = Inductance(
            np**2*(p1+p2+4*pc) + self.primary_leak_h,
            ns**2*(p1+pc) + self.secondary_leak_h,
            ns**2*(p2+pc) + self.secondary_leak_h,
            np*ns*(p1+2*pc), np*ns*(p2+2*pc), ns**2*pc,
        ).oriented((1, 1, polarity))
        return Network(
            inductance=matrix,
            copper_ohm=(self.primary_ohm, self.secondary_ohm, self.secondary_ohm),
            frequency_hz=self.frequency_hz, drive_v_rms=self.drive_v_rms,
            source_z_ohm=complex(self.source_ohm, self.source_reactance_ohm),
            separate_loads_ohm=(self.separate_input_ohm, self.separate_input_ohm),
            midpoint_load_ohm=self.amplifier_input_ohm,
        )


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
    separate: Solution


def solve(circuit, displacement_m, polarity):
    """polarity=+1: induced voltages M->R agree; -1: they oppose.

    R joins the outer ends, M is the winding junction, Rin is between M and R.
    Currents i1/i2 flow M->R, so i1+i2+V/Rin=0. The primary is voltage driven.
    Both topologies have finite loads and exactly the same Thevenin source.
    Open-circuit voltages remain as a separate diagnostic for older consumers.
    """
    network = circuit.network(displacement_m, polarity)
    midpoint = solve_network(network, "midpoint")
    separate = solve_network(network, "separate")
    ip, i1, i2 = midpoint.currents_a
    voltage = midpoint.secondary_v[0]
    p1, p2, pc = circuit.magnetic_paths(displacement_m)
    np, ns = circuit.primary_turns_per_half, circuit.secondary_turns
    jw = 2j * math.pi * circuit.frequency_hz
    l = network.inductance
    zp = network.source_z_ohm + circuit.primary_ohm + jw*l.lp_h
    m1, m2 = jw*l.mp1_h, jw*l.mp2_h
    open_ip = circuit.drive_v_rms / zp
    flux1 = p1 * (np * ip + ns * i1)
    flux2 = p2 * (np * ip + polarity * ns * i2)
    flux_shared = pc * (2*np*ip + ns*i1 + polarity*ns*i2)
    # Flux/area proxy for the assumed paths, not real core B or saturation proof.
    peak_b = math.sqrt(2) * max(abs(flux1), abs(flux2), abs(flux_shared)) / circuit.centre_area_m2
    return Response(ip, i1, i2, voltage, m1*open_ip, m2*open_ip, open_ip, peak_b, separate)


def rows(circuit):
    for polarity in (-1, 1):
        for fraction in (-0.25, -0.1, 0.0, 0.1, 0.25):
            x = fraction * circuit.gap_m
            result = solve(circuit, x, polarity)
            open_a, open_b = abs(result.open_1_v), abs(result.open_2_v)
            separate_a, separate_b = result.separate.secondary_v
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
                "m12_h": circuit.network(x, polarity).inductance.m12_h,
                "separate_primary_ma": abs(result.separate.currents_a[0]) * 1e3,
                "separate_secondary_1_ma": abs(result.separate.currents_a[1]) * 1e3,
                "separate_secondary_2_ma": abs(result.separate.currents_a[2]) * 1e3,
                "separate_1_real_mv": separate_a.real * 1e3,
                "separate_1_imag_mv": separate_a.imag * 1e3,
                "separate_2_real_mv": separate_b.real * 1e3,
                "separate_2_imag_mv": separate_b.imag * 1e3,
                "separate_ratio_b_minus_a": (abs(separate_b) - abs(separate_a)) / (
                    abs(separate_b) + abs(separate_a)),
            }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frequency-hz", type=float, default=2500)
    parser.add_argument("--drive-v-rms", type=float, default=1)
    parser.add_argument("--secondary-ohm", type=float, default=20)
    parser.add_argument("--gain", type=float, default=64)
    parser.add_argument("--source-ohm", type=float, default=1)
    parser.add_argument("--source-reactance-ohm", type=float, default=0)
    parser.add_argument("--separate-input-ohm", type=float, default=1e6)
    parser.add_argument("--amplifier-input-ohm", type=float, default=1e6)
    parser.add_argument("--shared-permeance-fraction", type=float, default=0.2)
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
