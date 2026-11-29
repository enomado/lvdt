#!/usr/bin/env python3
"""Instantaneous coupled-model fixtures for tests/physical_firmware.rs.

No board parameters: the ideal monitor observes the Thevenin source voltage,
not a DAC command. Fixed gains/dividers are declared in each case. A settled
period may be replayed because its complete magnetic state is periodic.
Amplitude steps and loss of drive are integrated from that state.
"""

import cmath
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import dataclass, replace
from functools import lru_cache, partial
import math
import sys

from ferromagnetic_model import Material, from_circuit
from ferromagnetic_study import AmplitudeStep, advance_cycle, periodic_response
from midpoint_study import Circuit


ADC_SAMPLES = 128
INSIDE_PERIOD_STEP_OFFSETS = (63.625, 63.875)
# Same integer timer divider as firmware, not nominal 2500 Hz.
FREQUENCY_HZ = 170_000_000 / 531 / ADC_SAMPLES


@dataclass(frozen=True)
class Case:
    name: str
    topology: str = "midpoint"
    x_um: float = 10
    drive_rms: float = .1
    polarity: int = -1
    load_ohm: float = 1000
    shift: int = 0
    reverse: bool = False
    swap: bool = False
    nonlinear: bool = False
    # Same saturation as `nonlinear`, but without pinning or viscosity: the
    # periodic state then depends on position only, not on travel history.
    saturating: bool = False
    steps: int = 512
    open_lead: bool = False

    @property
    def fixed_gains(self):
        if self.saturating:
            # Synthetic scales for PGA x2/x4 over the whole travel sweep: the
            # largest input peaks (3.62/3.62 V Separate, 1.19/2.55 V Midpoint)
            # stay within 1.3 V of the ADC bias. Separate compares the
            # channel moduli directly, so both its scales are equal.
            return (.09, .09) if self.topology == "separate" else (.5, .125)
        if self.nonlinear:
            return (.0625, .0625) if self.topology == "separate" else (.125, .0625)
        if self.drive_rms == .001:
            return (64., 64.)
        if self.topology == "separate":
            return (1., 1.)
        if self.polarity == 1:
            return (.5, 1.)
        return (1., 8.) if self.swap else (8., 1.)


def solve(case):
    # Time origin, ADC roles and labels do not change the magnetic problem.
    return _solve(replace(case, name="", shift=0, swap=False))


@lru_cache(maxsize=None)
def _solve(case):
    model = build_model(case)
    period = periodic_response(model, case.topology, FREQUENCY_HZ, case.drive_rms,
                               case.steps)
    return model, period


def build_model(case):
    circuit = replace(Circuit(), amplifier_input_ohm=case.load_ohm,
                      separate_input_ohm=case.load_ohm)
    saturating = case.nonlinear or case.saturating
    material = Material(saturation_polarization_t=.035 if saturating else .35,
                        pinning_a_m=20 if case.nonlinear else 0,
                        viscosity_a_s_per_m_t=.02 if case.nonlinear else 0)
    model = from_circuit(circuit, case.x_um*1e-6, case.polarity, material)
    if case.reverse:
        # Reverse both secondaries, including all their mutual terms. Merely
        # negating an ADC phasor would not check this circuit transformation.
        model = replace(model, paths=tuple(replace(p, turns=(p.turns[0],
                        -p.turns[1], -p.turns[2])) for p in model.paths))
    if case.open_lead:
        # Break in the amplifier signal lead: the secondary loop still exists,
        # but its external load is open. The ADC side is held at its bias.
        # This is NOT an internal winding break or a floating-input model.
        model = replace(model, midpoint_load_ohm=None)
    return model


def sampled(case):
    return sampled_period(case, solve(case)[1])


def sampled_period(case, period):
    assert case.steps % ADC_SAMPLES == 0
    stride = case.steps // ADC_SAMPLES
    values = []
    for k in range(ADC_SAMPLES):
        # Endpoint integrator -> samples at k*T/128. Integer rotation applies
        # to the WHOLE waveform, including harmonics, not just its phasor.
        step = period.samples[((k+case.shift)*stride-1) % case.steps]
        values.append(adc_inputs(case, step))
    return values


def adc_inputs(case, step):
    a = 0. if case.open_lead else step.secondary_v[0]
    b = step.secondary_v[1] if case.topology == "separate" else step.drive_v
    return (b, a) if case.swap else (a, b)


def excitation_transition(case, new_drive_rms, *, change_at_adc_sample=0.):
    """Step the envelope at a fractional ADC index measured from the block boundary."""
    model, before = solve(case)
    state = before.samples[-1].state
    cycles = []
    if change_at_adc_sample != 0:
        mixed = advance_cycle(
            model, case.topology, FREQUENCY_HZ, case.drive_rms, case.steps, state,
            amplitude_step=AmplitudeStep(change_at_adc_sample / ADC_SAMPLES, new_drive_rms),
        )
        cycles.append(mixed)
        state = mixed[-1].state
    # Only complete cycles at the new amplitude participate in settling.
    periodic_response(model, case.topology, FREQUENCY_HZ, new_drive_rms, case.steps,
                      initial_state=state, on_cycle=cycles.append)
    return before, tuple(cycles)


def transition_adc_period(case, cycle):
    # First ADC conversion is one sample interval after the boundary. Use the
    # same clock phase before and after the step, including the last endpoint.
    stride, remainder = divmod(len(cycle), ADC_SAMPLES)
    assert stride > 0 and remainder == 0
    return [adc_inputs(case, step) for step in cycle[stride-1::stride]]


def fundamental(values):
    """Independent floating sine/cosine projection, peak I+jQ firmware basis.

    Does not use Period.phasor, the integer LUT, ADC codes or Readout.
    """
    values = tuple(values)
    n = len(values)
    return 2/n*sum(v*complex(math.sin(math.tau*k/n), math.cos(math.tau*k/n))
                   for k, v in enumerate(values))


def oracle(case, values, phase):
    a, b = (fundamental(v[k] for v in values) for k in range(2))
    if case.topology == "separate":
        return complex((abs(b)-abs(a))/(abs(b)+abs(a)), 0), abs(a), abs(b)
    signal, ref = (b, a) if case.swap else (a, b)
    return signal/ref*cmath.exp(-1j*phase), abs(signal), abs(ref)


def cases():
    for topology in ("separate", "midpoint"):
        for x in (-30, -10, -5, 0, 5, 7, 10, 30):
            yield Case(f"{topology}_{x}", topology, x)
        yield Case(f"{topology}_drift", topology, drive_rms=.2, shift=37)
        # Second plateau for the multi-window run, after {topology}_-10.
        # Position and drive are assumed settled before its first ADC period.
        yield Case(f"{topology}_step", topology, x_um=17, drive_rms=.15)
        yield Case(f"{topology}_load", topology, load_ohm=20)
        yield Case(f"{topology}_agree", topology, polarity=1, x_um=0)
        yield Case(f"{topology}_reverse", topology, reverse=True)
        yield Case(f"{topology}_swap", topology, swap=True)
        yield Case(f"{topology}_linear", topology, drive_rms=.001)
        for steps in (256, 512, 1024):
            yield Case(f"{topology}_nonlinear_{steps}", topology, drive_rms=5,
                       nonlinear=True, steps=steps)
    yield Case("midpoint_open", open_lead=True)


def excitation_step_fixture(topology, change_at_adc_sample=0.):
    # Match both ADC paths to the AGC range at an initial x4. The source
    # monitor is ideal and the fixed front-end scales are synthetic.
    fixed = {"separate": (.28, .28), "midpoint": (5.8, .42)}[topology]
    case = Case("drive_step", topology, nonlinear=True, steps=256)
    before, cycles = excitation_transition(case, .2, change_at_adc_sample=change_at_adc_sample)
    periods = [transition_adc_period(case, cycle) for cycle in
               (before.samples, *cycles)]
    return case, fixed, periods


def emit_excitation_steps(writer):
    for topology in ("separate", "midpoint"):
        for offset in (0., *INSIDE_PERIOD_STEP_OFFSETS):
            case, fixed, periods = excitation_step_fixture(topology, offset)
            initial = periods[0]
            phase = cmath.phase(fundamental(v[0] for v in initial) /
                                fundamental(v[1] for v in initial))
            settled, _, _ = oracle(case, periods[-1], phase)
            writer.writerow(("drive_step", topology, phase, *fixed, settled.real, settled.imag, offset))
            for period in periods:
                writer.writerow(("period",))
                writer.writerows(("sample", a, b) for a, b in period)


def emit(writer):
    for case in cases():
        # One off-null phase for the declared topology/material/amplitude;
        # reuse it through position, drive drift, loading, swaps and reversal.
        # No phase is learnt from a zero or from the current measurement.
        calibration = Case("calibration", drive_rms=5 if case.nonlinear else (
            .001 if case.drive_rms == .001 else .1), nonlinear=case.nonlinear,
            steps=case.steps)
        cal = sampled(calibration)
        phase = cmath.phase(fundamental([v[0] for v in cal]) /
                            fundamental([v[1] for v in cal]))
        values = sampled(case)
        expected, peak_a, peak_b = oracle(case, values, phase)
        writer.writerow(("case", case.name, case.topology, int(case.swap), phase,
                         *case.fixed_gains, expected.real, expected.imag, peak_a, peak_b))
        writer.writerows(("sample", a, b) for a, b in values)
    emit_excitation_steps(writer)
    # Source loss, integrated without resetting currents, flux or pinning.
    case = Case("loss", drive_rms=5, nonlinear=True)
    model, period = solve(case)
    state = period.samples[-1].state
    writer.writerow(("loss",))
    for _ in range(66*ADC_SAMPLES):
        # Four physical substeps per ADC sample; keep even the decay transient.
        for _ in range(4):
            step = model.step(state, 1/FREQUENCY_HZ/ADC_SAMPLES/4, 0., "midpoint")
            state = step.state
        writer.writerow(("sample", step.secondary_v[0], step.drive_v))


# Travel sweep for the mechanical calibration: well inside the +/-100 um gap.
# Fit coordinates include both ends; check coordinates are distinct, off the
# fit grid and on both sides of the centre.
TRAVEL_FIT_UM = (-70, -45, -20, 0, 20, 45, 70)
TRAVEL_CHECK_UM = (-62, -55, -33, -8, 12, 38, 58)
# Drive per topology: at +/-70 um the peak |J|/Js reaches about 0.97
# (Separate) and 0.93 (Midpoint), while the harmonic energy of each input
# stays at 1.2 % and 0.84 %, below the 2 % Separate distortion limit. At
# 2 V RMS Separate saturates fully and the firmware rightly rejects the ends.
TRAVEL_DRIVE_RMS = {"separate": 1.1, "midpoint": 1.8}


def travel_case(topology, x_um, memory=False):
    """`memory` adds the pinning and viscosity of `nonlinear` to the saturation."""
    return Case(f"{topology}_travel_{x_um}", topology, x_um,
                drive_rms=TRAVEL_DRIVE_RMS[topology], saturating=True, nonlinear=memory,
                steps=256)


def peak_saturation(model, period):
    """Largest |J|/Js reached by any path in the period."""
    return max(abs(p.material.polarization_t(x)) / p.material.saturation_polarization_t
               for s in period.samples
               for p, x in zip(model.paths, s.state.reduced_fields))


def travel_point(case):
    model, period = solve(case)
    return sampled(case), peak_saturation(model, period)


def off_null_phase(topology, memory=False):
    # Off-null phase at the same material and drive, as in emit().
    cal = sampled(travel_case(topology, 10, memory))
    return cmath.phase(fundamental(v[0] for v in cal) / fundamental(v[1] for v in cal))


def emit_travel(writer):
    cases = [travel_case(t, x) for t in ("separate", "midpoint")
             for x in (*TRAVEL_FIT_UM, *TRAVEL_CHECK_UM)]
    # Positions are independent periodic solutions; the pool only shortens the run.
    with ProcessPoolExecutor(max_workers=4) as pool:
        points = list(pool.map(travel_point, cases))
    for topology in ("separate", "midpoint"):
        phase = off_null_phase(topology)
        for case, (values, saturation) in zip(cases, points):
            if case.topology != topology:
                continue
            expected, _, _ = oracle(case, values, phase)
            writer.writerow(("travel", topology, case.x_um, int(case.x_um in TRAVEL_FIT_UM),
                             phase, *case.fixed_gains, expected.real, expected.imag, saturation))
            writer.writerows(("sample", a, b) for a, b in values)


# Shortened travel of `travel-passes --points fit+2`: every fit coordinate
# and one check coordinate on each side of the centre.
TRAVEL_SHORT_CHECK_UM = (-33, 38)
TRAVEL_POINTS = {"all": (*TRAVEL_FIT_UM, *TRAVEL_CHECK_UM),
                 "fit+2": (*TRAVEL_FIT_UM, *TRAVEL_SHORT_CHECK_UM)}


def travel_passes(topology, backlash_um=0, xs=None, cycles=1, cycle_offset_um=0):
    """One continuous history: settle at the first plateau from the
    demagnetized state, step up through every travel coordinate `xs` (by
    default the whole travel, -70 to +70 um), then back down, `cycles` times.

    Each position starts from the last state of the previous one, so currents,
    flux, pinned polarization and viscosity carry over, also from one cycle
    to the next; the core is moved between two samples. Cycle k, counted
    from 1, stands (k - 1) * `cycle_offset_um` above the plateau coordinate,
    as a stage drifting between runs would leave it. On the way down the core
    stands `backlash_um` higher still, as a lead screw with backlash would
    leave it. Returns (cycle, direction, plateau coordinate, case, ADC period,
    saturation); `case.x_um` is where the core actually stands. The last
    plateau closes the up pass and opens the down pass.
    """
    xs = sorted(xs or TRAVEL_POINTS["all"])
    state, result = None, []
    for cycle in range(1, cycles + 1):
        drift = (cycle - 1)*cycle_offset_um
        for direction, order, offset in (("up", xs, drift), ("down", xs[::-1], drift + backlash_um)):
            for x in order:
                case = travel_case(topology, x + offset, memory=True)
                model = build_model(case)
                period = periodic_response(model, topology, FREQUENCY_HZ, case.drive_rms,
                                           case.steps, max_cycles=300, initial_state=state)
                state = period.samples[-1].state
                result.append((cycle, direction, x, case, sampled_period(case, period),
                               peak_saturation(model, period)))
    return result


def emit_travel_passes(writer, **history):
    """`pass` records: the core position, then the plateau coordinate the
    pass was meant to reach and, last, the cycle counted from 1. Position and
    plateau agree on the way up of the first cycle. `history` holds the
    keyword arguments of `travel_passes`."""
    topologies = ("separate", "midpoint")
    # Each history is sequential; the two topologies run side by side.
    with ProcessPoolExecutor(max_workers=2) as pool:
        histories = list(pool.map(partial(travel_passes, **history), topologies))
    for topology, history in zip(topologies, histories):
        phase = off_null_phase(topology, memory=True)
        for cycle, direction, plateau, case, values, saturation in history:
            expected, _, _ = oracle(case, values, phase)
            writer.writerow(("pass", topology, direction, case.x_um, int(plateau in TRAVEL_FIT_UM),
                             phase, *case.fixed_gains, expected.real, expected.imag, saturation,
                             plateau, cycle))
            writer.writerows(("sample", a, b) for a, b in values)


TRAVEL_PASSES_USAGE = ("usage: physical_firmware_study.py travel-passes [--backlash-um B] "
                       "[--cycles N] [--cycle-offset-um D] [--points all|fit+2]")


def travel_passes_arguments(args):
    """Keyword arguments of `travel_passes` from the `travel-passes` options."""
    history = {}
    names = {"--backlash-um": "backlash_um", "--cycles": "cycles",
             "--cycle-offset-um": "cycle_offset_um", "--points": "xs"}
    if len(args) % 2:
        sys.exit(TRAVEL_PASSES_USAGE)
    for option, value in zip(args[::2], args[1::2]):
        name = names.get(option)
        if name is None or name in history:
            sys.exit(TRAVEL_PASSES_USAGE)
        try:
            match name:
                case "cycles":
                    history[name] = int(value)
                    if history[name] < 1:
                        sys.exit("travel-passes: --cycles must be at least 1")
                case "xs":
                    history[name] = TRAVEL_POINTS[value]
                case _:
                    history[name] = float(value)
                    if not math.isfinite(history[name]):
                        sys.exit(f"travel-passes: {option} must be finite")
        except (ValueError, KeyError):
            sys.exit(TRAVEL_PASSES_USAGE)
    return history


def main():
    if sys.argv[1:] == ["travel"]:
        emit_travel(csv.writer(sys.stdout))
        return
    if sys.argv[1:2] == ["travel-passes"]:
        emit_travel_passes(csv.writer(sys.stdout), **travel_passes_arguments(sys.argv[2:]))
        return
    if sys.argv[1:]:
        sys.exit("usage: physical_firmware_study.py [travel|travel-passes [options]]\n"
                 + TRAVEL_PASSES_USAGE)
    emit(csv.writer(sys.stdout))


if __name__ == "__main__":
    main()
