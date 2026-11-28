import cmath
from dataclasses import replace
import math
import unittest

from linear_reference import reference
from midpoint_study import Circuit
from physical_firmware_study import (
    Case, FREQUENCY_HZ, excitation_transition, fundamental, sampled, solve,
    transition_adc_period,
)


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


if __name__ == "__main__":
    unittest.main()
