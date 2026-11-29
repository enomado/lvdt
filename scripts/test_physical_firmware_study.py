import cmath
from dataclasses import replace
import math
import unittest

from coupled_circuit import solve_dense
from ferromagnetic_study import AmplitudeStep, advance_cycle
from linear_reference import reference
from midpoint_study import Circuit
from physical_firmware_study import (
    ADC_SAMPLES, INSIDE_PERIOD_STEP_OFFSETS, Case, FREQUENCY_HZ, TRAVEL_FIT_UM,
    excitation_transition, fundamental, sampled, solve, transition_adc_period, travel_passes,
    travel_passes_arguments,
)


def linear_step_samples(network, topology, new_rms, offset):
    """Sinusoidal particular solutions joined by exp(-L⁻¹R Δt) on the right."""
    old, _ = reference(network, topology)
    new, _ = reference(replace(network, drive_v_rms=new_rms), topology)
    rp, r1, r2 = network.copper_ohm
    rp += network.source_z_ohm.real
    if topology == "separate":
        a, b = network.separate_loads_ohm
        resistance = ((rp, 0, 0), (0, r1+a, 0), (0, 0, r2+b))
    else:
        r = network.midpoint_load_ohm
        resistance = ((rp, 0, 0), (0, r1+r, r), (0, r, r2+r))
    generator = tuple(zip(*(solve_dense(network.inductance.rows(), col)
                            for col in zip(*resistance))))
    interval = 1/network.frequency_hz/ADC_SAMPLES

    def sinusoid(phasors, index):
        phase = math.sqrt(2)*cmath.exp(1j*math.tau*index/ADC_SAMPLES)
        return tuple((p*phase).real for p in phasors)

    def propagate(value, duration):
        # Over one ADC interval for this finite-load test, the series reaches
        # roundoff. This evaluates the homogeneous solution of the linear ODE.
        term = value
        result = value
        for n in range(1, 33):
            term = tuple(-duration/n*sum(a.real*b for a, b in zip(row, term))
                         for row in generator)
            result = tuple(a+b for a, b in zip(result, term))
        assert max(map(abs, term)) < 1e-16
        return result

    # Currents are continuous at the source step. The compensating natural
    # response is the difference between the two particular solutions there.
    residual = tuple(a-b for a, b in zip(sinusoid(old, offset), sinusoid(new, offset)))
    previous = offset
    for k in range(1, ADC_SAMPLES+1):
        if k <= offset:
            currents = sinusoid(old, k)
        else:
            residual = propagate(residual, (k-previous)*interval)
            currents = tuple(a+b for a, b in zip(sinusoid(new, k), residual))
            previous = k
        _, i1, i2 = currents
        if topology == "separate":
            voltages = (-a*i1, -b*i2)
        else:
            voltages = (-r*(i1+i2),)*2
        yield (*currents, *voltages)


class PhysicalFirmwareTests(unittest.TestCase):
    def test_drive_step_retains_state_and_settles(self):
        for topology in ("separate", "midpoint"):
            with self.subTest(topology=topology):
                case = Case("drive_step", topology, nonlinear=True, steps=256)
                model, _ = solve(case)
                before, cycles = excitation_transition(case, .2)
                old = before.samples[-1].state
                dt = 1/FREQUENCY_HZ/case.steps
                drive = math.sqrt(2)*.2*math.cos(math.tau/case.steps)
                # The first new step starts from all fields of the old endpoint.
                first = cycles[0][0]
                self.assertEqual(first, model.step(old, dt, drive, topology))
                self.assertGreater(sum(s.hysteresis_loss_j for s in cycles[0]), 0)
                self.assertGreater(sum(s.viscous_loss_j for s in cycles[0]), 0)
                self.assertLess(abs(first.balance_error_j), 1e-12)
                for n, cycle in enumerate(cycles, 1):
                    self.assertAlmostEqual(cycle[-1].state.time_s, old.time_s+n/FREQUENCY_HZ,
                                           delta=1e-12)

                transient = transition_adc_period(case, cycles[0])
                settled = transition_adc_period(case, cycles[-1])
                previous = transition_adc_period(case, cycles[-2])
                self.assertGreater(max(abs(a[0]-b[0]) for a, b in zip(transient, settled)), .005)
                self.assertLess(max(abs(a[0]-b[0]) for a, b in zip(previous, settled)), 1e-7)

    def test_inside_period_step_splits_the_implicit_step_and_preserves_adc_clock(self):
        case = Case("drive_step", "separate", nonlinear=True, steps=256)
        model, before = solve(case)
        state = before.samples[-1].state
        dt = 1/FREQUENCY_HZ/case.steps
        interval = 1/FREQUENCY_HZ/ADC_SAMPLES

        def drive(rms, sample):
            return math.sqrt(2)*rms*math.cos(math.tau*sample/ADC_SAMPLES)

        # Both events are in the same implicit step (63.5, 64]. The aligned
        # case also checks the tie rule and that no zero-length step is taken.
        for offset in (63.5, *INSIDE_PERIOD_STEP_OFFSETS):
            with self.subTest(offset=offset):
                mixed = advance_cycle(
                    model, case.topology, FREQUENCY_HZ, case.drive_rms, case.steps, state,
                    amplitude_step=AmplitudeStep(offset/ADC_SAMPLES, .2),
                )
                self.assertEqual(len(mixed), case.steps)
                prior = mixed[126]
                self.assertEqual(prior.drive_v, drive(.1, 63.5))
                at_change = prior.state
                left = None
                if offset > 63.5:
                    left = model.step(at_change, (offset-63.5)*interval,
                                      drive(.1, offset), case.topology)
                    at_change = left.state
                after = model.step(at_change, (64-offset)*interval, drive(.2, 64), case.topology)
                endpoint = mixed[127]
                self.assertEqual(endpoint.state, after.state)
                self.assertEqual(endpoint.drive_v, after.drive_v)
                self.assertEqual(endpoint.secondary_v, after.secondary_v)
                if left is None:
                    self.assertEqual(endpoint, after)
                else:
                    for name in ("source_work_j", "resistive_loss_j", "hysteresis_loss_j",
                                 "viscous_loss_j", "numerical_loss_j", "stored_change_j"):
                        self.assertEqual(getattr(endpoint, name), getattr(left, name)+getattr(after, name))
                    self.assertLess(abs(endpoint.balance_error_j), 1e-12)
                for index, sample in enumerate(mixed, 1):
                    self.assertAlmostEqual(sample.state.time_s, state.time_s+index*dt, delta=1e-13)
                adc = transition_adc_period(case, mixed)
                self.assertEqual(len(adc), ADC_SAMPLES)
                self.assertEqual(adc[62:64], [mixed[k].secondary_v for k in (125, 127)])

    def test_inside_period_step_matches_piecewise_linear_circuit(self):
        offset = 63.7  # Off the integration grid at both resolutions.
        for topology in ("separate", "midpoint"):
            with self.subTest(topology=topology):
                circuit = replace(Circuit(), frequency_hz=FREQUENCY_HZ, drive_v_rms=.001,
                                  separate_input_ohm=20, amplifier_input_ohm=20)
                expected = list(linear_step_samples(circuit.network(10e-6, -1), topology, .002, offset))
                currents, voltages = reference(circuit.network(10e-6, -1), topology)
                scales = [math.sqrt(2)*abs(x) for x in (*currents, *voltages)]
                errors = []
                for steps in (2048, 4096):
                    case = Case("linear_step", topology, drive_rms=.001, load_ohm=20, steps=steps)
                    model, before = solve(case)
                    mixed = advance_cycle(
                        model, topology, FREQUENCY_HZ, case.drive_rms, steps, before.samples[-1].state,
                        amplitude_step=AmplitudeStep(offset/ADC_SAMPLES, .002),
                    )
                    stride = steps//ADC_SAMPLES
                    # Compare all three currents and both terminal voltages.
                    # Normalize each error by its own pre-step sinusoidal peak.
                    errors.append(max(
                        abs(a-b)/scale
                        for step, row in zip(mixed[stride-1::stride], expected)
                        for a, b, scale in zip((*step.state.currents_a, *step.secondary_v), row, scales)
                    ))
                self.assertLess(errors[1], .65*errors[0])
                self.assertLess(errors[1], .008)
                print(f"\n{topology}: linear step max normalized errors {errors}")

    def test_inside_period_step_iq_converges_with_material_memory(self):
        for topology in ("separate", "midpoint"):
            projections = {offset: [] for offset in INSIDE_PERIOD_STEP_OFFSETS}
            for steps in (256, 512, 1024):
                case = Case("drive_step", topology, nonlinear=True, steps=steps)
                model, before = solve(case)
                old = before.samples[-1].state
                for offset, iq in projections.items():
                    mixed = advance_cycle(
                        model, topology, FREQUENCY_HZ, case.drive_rms, steps, old,
                        amplitude_step=AmplitudeStep(offset/ADC_SAMPLES, .2),
                    )
                    self.assertGreater(sum(s.hysteresis_loss_j for s in mixed), 0)
                    self.assertGreater(sum(s.viscous_loss_j for s in mixed), 0)
                    adc = transition_adc_period(case, mixed)
                    iq.append(tuple(fundamental(v[k] for v in adc) for k in range(2)))

            for offset, (coarse, medium, fine) in projections.items():
                with self.subTest(topology=topology, offset=offset):
                    changes = [tuple(abs(a-b) for a, b in zip(left, right))
                               for left, right in ((coarse, medium), (medium, fine))]
                    # The source monitor in Midpoint is evaluated exactly at
                    # ADC times. Convergence concerns the inductive channels.
                    channels = 2 if topology == "separate" else 1
                    for previous, current in zip(changes[0][:channels], changes[1][:channels]):
                        self.assertLess(current, .65*previous)
                    if topology == "midpoint":
                        self.assertEqual(coarse[1], medium[1])
                        self.assertEqual(medium[1], fine[1])
                    print(f"\n{topology}, offset {offset}: changes in I/Q (Vpeak) {changes}")

    def test_small_signal_waveform_against_independent_linear_circuit(self):
        errors = []
        for topology in ("separate", "midpoint"):
            case = Case("linear", topology, drive_rms=.001)
            model, period = solve(case)
            circuit = replace(Circuit(), frequency_hz=FREQUENCY_HZ,
                              drive_v_rms=.001, amplifier_input_ohm=1000,
                              separate_input_ohm=1000)
            # Independent Schur-complement circuit oracle; no 5x5 Newton or
            # time integrator. Compare all currents/voltages, not only a ratio
            # which could hide a common amplitude or phase error.
            currents, voltages = reference(circuit.network(10e-6, -1), topology)
            actual = [fundamental(s.state.currents_a[k] for s in period.samples)
                      / (1j*math.sqrt(2)) for k in range(3)]
            actual += [fundamental(s.secondary_v[k] for s in period.samples)
                       / (1j*math.sqrt(2)) for k in range(2)]
            # fundamental indexes at t=k*dt, but model stores (k+1)*dt.
            actual = [a*cmath.exp(-1j*math.tau/case.steps) for a in actual]
            error = max(abs(a-b)/abs(b) for a, b in zip(actual, (*currents, *voltages)))
            self.assertLess(error, .006)
            self.assertLess(period.periodicity_error, 1e-7)
            self.assertGreater(abs(currents[1]), 0)
            errors.append(error)
        print("\n512-step linear oracle max relative errors separate/midpoint:", errors)

    def test_nonlinear_sampled_readout_converges_and_retains_harmonics(self):
        for topology in ("separate", "midpoint"):
            responses = []
            alias_errors = []
            harmonic = 0
            for steps in (256, 512, 1024):
                case = Case("nonlinear", topology, drive_rms=5, nonlinear=True, steps=steps)
                model, period = solve(case)
                a, b = (fundamental(v[k] for v in sampled(case)) for k in range(2))
                if topology == "separate":
                    responses.append(complex((abs(b)-abs(a))/(abs(b)+abs(a))))
                else:
                    responses.append(a/b)
                # Fine-grid harmonic integration is independent of 128-sample
                # downsampling and distinguishes alias error from integration.
                fine = fundamental(s.secondary_v[0] for s in period.samples)
                fine *= cmath.exp(-1j*math.tau/steps)
                alias_errors.append(abs(a-fine))
                # Independent DFT folding identity: every fine-grid frequency
                # 1+m*128 lands in the ADC fundamental. Check the actual error,
                # rather than demanding an unjustified small alias bound for
                # a sharp saturated waveform without an analog low-pass.
                ordered = (period.samples[-1], *period.samples[:-1])
                folded = 0j
                for harmonic_bin in range(129, steps, 128):
                    folded += 2j/steps*sum(s.secondary_v[0]*cmath.exp(
                        -1j*math.tau*harmonic_bin*k/steps) for k, s in enumerate(ordered))
                self.assertLess(abs((a-fine)-folded), 1e-11)
                harmonic = abs(period.phasor((s.state.currents_a[0] for s in period.samples), 3)
                               / period.current_phasors_a()[0])
                self.assertGreater(sum(s.hysteresis_loss_j for s in period.samples), 0)
                self.assertGreater(sum(s.viscous_loss_j for s in period.samples), 0)
                self.assertLess(period.periodicity_error, 1e-7)
                self.assertLess(max(abs(s.balance_error_j) for s in period.samples), 1e-12)
            coarse = abs(responses[1]-responses[0])
            fine = abs(responses[2]-responses[1])
            self.assertLess(fine, .7*coarse)
            self.assertGreater(harmonic, .01)  # Saturation stimulus really distorted.
            print(f"\n{topology}: ratio changes 256->512 {coarse:.8g}, 512->1024 {fine:.8g}; "
                  f"max ADC sampling alias {max(alias_errors):.8g} Vpeak; Ip3/Ip1 {harmonic:.8g}")

    def test_midpoint_null_carries_current_and_open_lead_keeps_secondary_loop(self):
        for case in (Case("zero", x_um=0), Case("open", open_lead=True)):
            model, period = solve(case)
            self.assertGreater(max(abs(s.state.currents_a[1]) for s in period.samples), .001)
            for s in period.samples:
                load_current = 0 if case.open_lead else s.secondary_v[0]/case.load_ohm
                self.assertAlmostEqual(sum(s.state.currents_a[1:])+load_current, 0, delta=1e-11)
            if case.x_um == 0:
                self.assertLess(max(abs(s.secondary_v[0]) for s in period.samples), 1e-12)
            else:
                # Voltage still exists on the sensor side of the broken lead.
                self.assertGreater(max(abs(s.secondary_v[0]) for s in period.samples), .001)
                self.assertTrue(all(v[0] == 0 for v in sampled(case)))

    def test_travel_passes_backlash_moves_the_core_on_the_way_down(self):
        # Short travel for runtime: up through 0, 5 and 10 um, then down with
        # 5 um of backlash, the core at 15, 10 and 5 um.
        history = travel_passes("midpoint", backlash_um=5, xs=(0, 5, 10))
        self.assertEqual([(k, d, plateau, case.x_um) for k, d, plateau, case, _, _ in history],
                         [(1, "up", 0, 0), (1, "up", 5, 5), (1, "up", 10, 10),
                          (1, "down", 10, 15), (1, "down", 5, 10), (1, "down", 0, 5)])
        ratio = {(d, case.x_um): fundamental(v[0] for v in values)/fundamental(v[1] for v in values)
                 for _, d, _, case, values, _ in history}
        # The core reached from above reads as the core reached from below at
        # the same position: the history leaves only the convergence error.
        for x in (5, 10):
            self.assertLess(abs(ratio["down", x] - ratio["up", x]), 1e-6*abs(ratio["up", x]))
        # The down plateau 5 um reads the core 5 um higher.
        shift = abs(ratio["down", 10] - ratio["up", 5])
        self.assertGreater(shift, 0.2*abs(ratio["up", 5]))

    def test_travel_passes_cycles_drift_the_core_and_keep_the_history(self):
        # Two cycles over 0, 5 and 10 um with 2 um of backlash; the second
        # cycle stands 5 um higher, so it revisits 5 and 10 um on the way up
        # and 7 and 12 um on the way down after the material went through
        # the whole first cycle.
        history = travel_passes("midpoint", backlash_um=2, xs=(0, 5, 10), cycles=2,
                                cycle_offset_um=5)
        self.assertEqual([(k, d, plateau, case.x_um) for k, d, plateau, case, _, _ in history],
                         [(1, "up", 0, 0), (1, "up", 5, 5), (1, "up", 10, 10),
                          (1, "down", 10, 12), (1, "down", 5, 7), (1, "down", 0, 2),
                          (2, "up", 0, 5), (2, "up", 5, 10), (2, "up", 10, 15),
                          (2, "down", 10, 17), (2, "down", 5, 12), (2, "down", 0, 7)])
        ratio = {(k, case.x_um): fundamental(v[0] for v in values)/fundamental(v[1] for v in values)
                 for k, _, _, case, values, _ in history}
        # The second cycle reads as the first at the same core position: the
        # history of the first cycle leaves only the convergence error.
        for x in (5, 7, 10, 12):
            self.assertLess(abs(ratio[2, x] - ratio[1, x]), 1e-6*abs(ratio[1, x]))
        # The same plateau of the second cycle reads the core 5 um higher.
        shift = abs(ratio[2, 5] - ratio[1, 0])
        self.assertGreater(shift, 0.2*abs(ratio[2, 5]))

    def test_travel_passes_options(self):
        self.assertEqual(travel_passes_arguments([]), {})
        self.assertEqual(
            travel_passes_arguments(["--cycles", "2", "--cycle-offset-um", "-1.5",
                                     "--backlash-um", "2", "--points", "fit+2"]),
            {"cycles": 2, "cycle_offset_um": -1.5, "backlash_um": 2.0,
             "xs": (*TRAVEL_FIT_UM, -33, 38)})
        for bad in (["--cycles"], ["--cycles", "0"], ["--cycles", "1.5"], ["--points", "fit"],
                    ["--backlash-um", "nan"], ["--cycles", "2", "--cycles", "3"], ["--depth", "1"]):
            with self.assertRaises(SystemExit, msg=bad):
                travel_passes_arguments(bad)


if __name__ == "__main__":
    unittest.main()
