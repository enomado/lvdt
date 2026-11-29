#!/usr/bin/env python3
"""Illustrative saturating LVDT; real resistive terminations, SI waveform CSV.

Defaults are assumptions, not a material grade or a sensor measurement.
The old midpoint_study.py remains the independent linear phasor path.
"""

import argparse
import cmath
import csv
from dataclasses import dataclass, replace
import math
import sys

from ferromagnetic_model import Material, from_circuit
from midpoint_study import Circuit


@dataclass(frozen=True)
class Period:
    samples: tuple
    cycles: int
    periodicity_error: float

    def phasor(self, values, harmonic=1):
        """RMS Fourier coefficient with exp(+j omega t), endpoint samples."""
        count = len(self.samples)
        return math.sqrt(2)/count * sum(v*cmath.exp(-2j*math.pi*harmonic*(k+1)/count)
                                         for k, v in enumerate(values))

    def current_phasors_a(self):
        return tuple(self.phasor(s.state.currents_a[k] for s in self.samples) for k in range(3))

    def voltage_phasors_v(self):
        return tuple(self.phasor(s.secondary_v[k] for s in self.samples) for k in range(2))


@dataclass(frozen=True)
class AmplitudeStep:
    cycle_fraction: float
    drive_v_rms: float

    def __post_init__(self):
        if (not 0 < self.cycle_fraction < 1 or not math.isfinite(self.drive_v_rms)
                or self.drive_v_rms < 0):
            raise ValueError("amplitude step requires an interior phase and finite nonnegative RMS drive")


def advance_cycle(model, topology, frequency_hz, drive_v_rms, steps_per_cycle, state, *,
                  amplitude_step=None):
    """Advance one cycle and return only the regular grid endpoints.

    Evaluate the sinusoid at the end of each implicit step. At a jump the
    step ending there uses the left limit, then the remainder starts with
    that full magnetic state and uses the new envelope. A jump exactly on
    the grid therefore retains the endpoint on the old side of the jump.
    The output interval's energy ledger includes both substeps.
    """
    dt = 1/frequency_hz/steps_per_cycle
    peak = math.sqrt(2)*drive_v_rms
    if amplitude_step is not None:
        change = amplitude_step.cycle_fraction * steps_per_cycle
    samples = []
    for k in range(1, steps_per_cycle+1):
        duration = dt
        left = None
        if amplitude_step is not None and change < k:
            fraction = change - (k-1)
            if fraction > 0:
                left_drive = peak * math.cos(math.tau * amplitude_step.cycle_fraction)
                left = model.step(state, dt*fraction, left_drive, topology)
                state = left.state
                duration *= k - change
            peak = math.sqrt(2)*amplitude_step.drive_v_rms
            amplitude_step = None
        drive = peak * math.cos(math.tau*k/steps_per_cycle)
        step = model.step(state, duration, drive, topology)
        if left is not None:
            step = replace(
                step, source_work_j=left.source_work_j + step.source_work_j,
                resistive_loss_j=left.resistive_loss_j + step.resistive_loss_j,
                hysteresis_loss_j=left.hysteresis_loss_j + step.hysteresis_loss_j,
                viscous_loss_j=left.viscous_loss_j + step.viscous_loss_j,
                numerical_loss_j=left.numerical_loss_j + step.numerical_loss_j,
                stored_change_j=left.stored_change_j + step.stored_change_j,
            )
        state = step.state
        samples.append(step)
    return tuple(samples)


def periodic_response(model, topology, frequency_hz, drive_v_rms, steps_per_cycle=256,
                      max_cycles=100, periodic_tolerance=1e-7, initial_state=None, *,
                      on_cycle=None):
    """Advance state continuously; refuse to label an unsettled trace periodic.

    Compare the entire last two cycles in currents, flux and polarization.
    Resume a prepared state by passing it explicitly; never erase pinning memory.
    on_cycle receives each completed cycle, including the unsettled ones.
    A scalar model cannot represent all real minor loops or magnetic aging.
    """
    if (not math.isfinite(frequency_hz) or frequency_hz <= 0
            or not math.isfinite(drive_v_rms) or drive_v_rms < 0
            or not isinstance(steps_per_cycle, int) or steps_per_cycle < 16
            or not isinstance(max_cycles, int) or max_cycles < 2
            or not math.isfinite(periodic_tolerance) or periodic_tolerance <= 0):
        raise ValueError("positive frequency/tolerance, nonnegative RMS drive, >=16 steps and >=2 cycles required")
    state = model.demagnetized_state() if initial_state is None else initial_state
    previous = None
    for cycle in range(1, max_cycles+1):
        samples = advance_cycle(model, topology, frequency_hz, drive_v_rms, steps_per_cycle, state)
        state = samples[-1].state
        if on_cycle is not None:
            on_cycle(samples)
        # Physical scales keep units from being mixed in the stopping criterion.
        channels = [tuple(s.state.currents_a[k] for s in samples) for k in range(3)]
        for k, path in enumerate(model.paths):
            channels.append(tuple(s.state.fluxes_wb[k]/path.area_m2 for s in samples))
            channels.append(tuple(path.material.polarization_t(s.state.reduced_fields[k])
                                  for s in samples))
        if previous is not None:
            error = max(max(abs(a-b) for a, b in zip(new, old)) / max(
                1e-9, max(abs(v) for v in (*new, *old))) for new, old in zip(channels, previous))
            if error <= periodic_tolerance:
                return Period(samples, cycle, error)
        previous = channels
    raise ArithmeticError(f"not periodic after {max_cycles} cycles (relative change {error:.3g})")


def summary(period, model, topology, frequency_hz, drive_v_rms):
    ip, i1, i2 = period.current_phasors_a()
    v1, v2 = period.voltage_phasors_v()
    duration = 1/frequency_hz
    row = dict(topology=topology, frequency_hz=frequency_hz, drive_v_rms=drive_v_rms,
               cycles=period.cycles, periodicity_error=period.periodicity_error,
               primary_real_a=ip.real, primary_imag_a=ip.imag,
               secondary_1_rms_a=abs(i1), secondary_2_rms_a=abs(i2),
               secondary_1_real_v=v1.real, secondary_1_imag_v=v1.imag,
               secondary_2_real_v=v2.real, secondary_2_imag_v=v2.imag,
               primary_h3_over_h1=(abs(period.phasor(
                   (s.state.currents_a[0] for s in period.samples), 3))/abs(ip) if ip else 0),
               peak_path_b_t=max(abs(s.state.fluxes_wb[k]/p.area_m2)
                                 for s in period.samples for k, p in enumerate(model.paths)))
    for name in ("source_work_j", "resistive_loss_j", "hysteresis_loss_j", "viscous_loss_j",
                 "numerical_loss_j", "stored_change_j", "balance_error_j"):
        row[name.removesuffix("_j")+"_w"] = sum(getattr(s, name) for s in period.samples)/duration
    return row


def waveform(period, model):
    for s in period.samples:
        row = dict(time_s=s.state.time_s, drive_v=s.drive_v, primary_a=s.state.currents_a[0],
                   secondary_1_a=s.state.currents_a[1], secondary_2_a=s.state.currents_a[2],
                   secondary_1_v=s.secondary_v[0], secondary_2_v=s.secondary_v[1])
        for k, path in enumerate(model.paths):
            row[f"path_{k}_b_t"] = s.state.fluxes_wb[k]/path.area_m2
            row[f"path_{k}_j_t"] = path.material.polarization_t(s.state.reduced_fields[k])
        yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topology", choices=("separate", "midpoint"), default="midpoint")
    parser.add_argument("--frequency-hz", type=float, default=2500)
    parser.add_argument("--drive-v-rms", type=float, default=1)
    parser.add_argument("--x-um", type=float, default=10)
    parser.add_argument("--polarity", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--input-ohm", type=float, default=1000)
    parser.add_argument("--saturation-polarization-t", type=float, default=.35)
    parser.add_argument("--reversible-relative-permeability", type=float, default=2200)
    parser.add_argument("--pinning-a-m", type=float, default=0)
    parser.add_argument("--viscosity-a-s-per-m-t", type=float, default=0)
    parser.add_argument("--steps-per-cycle", type=int, default=256)
    parser.add_argument("--max-cycles", type=int, default=100)
    parser.add_argument("--waveform", action="store_true")
    args = parser.parse_args()
    try:
        circuit = replace(Circuit(), amplifier_input_ohm=args.input_ohm,
                          separate_input_ohm=args.input_ohm)
        material = Material(args.saturation_polarization_t, args.reversible_relative_permeability,
                            args.pinning_a_m, args.viscosity_a_s_per_m_t)
        model = from_circuit(circuit, args.x_um*1e-6, args.polarity, material)
        period = periodic_response(model, args.topology, args.frequency_hz, args.drive_v_rms,
                                   args.steps_per_cycle, args.max_cycles)
    except (ValueError, ArithmeticError) as error:
        parser.error(str(error))
    rows = waveform(period, model) if args.waveform else iter((summary(
        period, model, args.topology, args.frequency_hz, args.drive_v_rms),))
    first = next(rows)
    writer = csv.DictWriter(sys.stdout, fieldnames=first.keys())
    writer.writeheader()
    writer.writerow(first)
    writer.writerows(rows)


if __name__ == "__main__":
    main()
