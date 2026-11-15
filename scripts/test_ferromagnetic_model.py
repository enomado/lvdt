import csv
from dataclasses import replace
import io
import math
from types import SimpleNamespace
import unittest

from coupled_circuit import Inductance
from ferromagnetic_model import MU0, Material, Path, from_circuit
from ferromagnetic_study import periodic_response, summary, waveform
from linear_reference import reference
from midpoint_study import Circuit


class MaterialTests(unittest.TestCase):
    def test_reversible_curve_saturation_tangent_and_storage(self):
        m = Material()
        p = Path((62, 200, 0), 1e6, 3e-5, .025, m)
        previous_polarization = 0
        for h in (.001, 1, 100, 1000, 1e5):
            # Independent imposed-H oracle: B = mu0 H + Js tanh(H/Hk).
            x = h/m.knee_a_m
            j = m.saturation_polarization_t*math.tanh(x)
            flux = p.area_m2*(MU0*h+j)
            mmf = p.gap_reluctance_a_per_wb*flux+p.core_length_m*h
            actual, actual_x, tangent = p.at_mmf(mmf, 0, 1e-5)
            self.assertAlmostEqual(actual, flux, delta=1e-16)
            self.assertAlmostEqual(actual_x, x, delta=1e-8)
            differential_mu = MU0+m.saturation_polarization_t/m.knee_a_m*(1-math.tanh(x)**2)
            expected_tangent = 1/(p.gap_reluctance_a_per_wb+p.core_length_m/(
                p.area_m2*differential_mu))
            self.assertAlmostEqual(tangent/expected_tangent, 1, delta=1e-10)
            self.assertGreaterEqual(j, previous_polarization)
            self.assertLessEqual(j, m.saturation_polarization_t)
            self.assertGreater(p.energy_j(flux, x), 0)
            previous_polarization = j
        for x in (.001, .1, 1, 5):
            dx = 1e-5*max(.01, x)
            du = m.polarization_energy_j_m3(x+dx)-m.polarization_energy_j_m3(x-dx)
            dj = m.polarization_t(x+dx)-m.polarization_t(x-dx)
            self.assertAlmostEqual(du/dj/(m.knee_a_m*x), 1, delta=2e-6)

    def test_pinning_history_minor_loops_and_analytic_cycle_energy(self):
        m = Material(pinning_a_m=20)
        p = Path((62, 200, 0), 1e6, 3e-5, .025, m)
        volume = p.area_m2*p.core_length_m
        traces = []
        for dt in (1e-3, 1e-6):
            x = 0
            trace, loss = [], 0
            peak_h = 200
            # Piecewise monotone H, two periods; independent scalar play update.
            fields = [peak_h*math.cos(2*math.pi*k/512) for k in range(1025)]
            for k, h in enumerate(fields):
                expected_x = min(max(x, (h-m.pinning_a_m)/m.knee_a_m),
                                 (h+m.pinning_a_m)/m.knee_a_m)
                j = m.polarization_t(expected_x)
                flux = p.area_m2*(MU0*h+j)
                mmf = p.gap_reluctance_a_per_wb*flux+p.core_length_m*h
                actual_flux, next_x, _ = p.at_mmf(mmf, x, dt)
                self.assertAlmostEqual(next_x, expected_x, delta=1e-10)
                self.assertAlmostEqual(actual_flux, flux, delta=1e-16)
                if k > 512:
                    loss += volume*m.pinning_a_m*abs(j-m.polarization_t(x))
                trace.append((actual_flux, next_x))
                x = next_x
            # Closed symmetric major loop: total variation of J is 4*Jmax.
            expected_loss = 4*volume*m.pinning_a_m*m.polarization_t(
                (peak_h-m.pinning_a_m)/m.knee_a_m)
            self.assertAlmostEqual(loss/expected_loss, 1, delta=1e-12)
            traces.append(trace)
        self.assertEqual(traces[0], traces[1])  # Quasistatic loop independent of frequency.
        # Same zero MMF after opposite preparations retains opposite polarization.
        _, positive_x, _ = p.at_mmf(100, 0, 1e-5)
        positive = p.at_mmf(0, positive_x, 1e-5)
        negative = p.at_mmf(0, -positive_x, 1e-5)
        self.assertGreater(positive[1], 0)
        self.assertAlmostEqual(positive[0], -negative[0], delta=1e-16)
        self.assertAlmostEqual(positive[1], -negative[1], delta=1e-12)
        self.assertGreater(abs(positive[0]), 1e-10)
        # A virgin subthreshold excursion sticks, with no irreversible change.
        a = p.core_length_m+MU0*p.gap_reluctance_a_per_wb*p.area_m2
        for field in (5, -5, 0):
            self.assertEqual(p.at_mmf(a*field, 0, 1e-5)[1], 0)
        # Nested reversals, not just one major sinusoidal loop. The expected
        # play interval is evaluated from imposed H independently of gap MMF.
        x = 0
        for h in (200, 170, 190, 120, 160, -50, 0, -30, -200, 200):
            expected = min(max(x, (h-m.pinning_a_m)/m.knee_a_m),
                           (h+m.pinning_a_m)/m.knee_a_m)
            flux = p.area_m2*(MU0*h+m.polarization_t(expected))
            mmf = p.gap_reluctance_a_per_wb*flux+p.core_length_m*h
            _, x, _ = p.at_mmf(mmf, x, 1e-5)
            self.assertAlmostEqual(x, expected, delta=1e-12)

    def test_reversible_law_has_no_hidden_history(self):
        p = Path((62, 200, 0), 1e6, 3e-5, .025, Material())
        for force in (-40, 0, 40):
            a = p.at_mmf(force, -2, 1e-6)
            b = p.at_mmf(force, 3, 1e-3)
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y, delta=1e-12)

    def test_physical_loss_scaling_at_prescribed_polarization_excursion(self):
        m = Material(pinning_a_m=20, viscosity_a_s_per_m_t=.02)
        p = Path((62, 200, 0), 1e6, 3e-5, .025, m)
        volume = p.area_m2*p.core_length_m
        results = {}
        for frequency in (500, 2500):
            for amplitude in (.05, .1):
                count = 1024
                dt, x, hysteresis, viscous = 1/frequency/count, 0, 0, 0
                for k in range(1, count+1):
                    # Prescribe J independently, calculate the H required by
                    # backward Euler, then invert the magnetic path to recover J.
                    j = amplitude*math.sin(2*math.pi*k/count)
                    dj = j-m.polarization_t(x)
                    expected_x = math.atanh(j/m.saturation_polarization_t)
                    h = m.knee_a_m*expected_x+math.copysign(m.pinning_a_m, dj)+m.viscosity_a_s_per_m_t*dj/dt
                    flux = p.area_m2*(MU0*h+j)
                    mmf = p.gap_reluctance_a_per_wb*flux+p.core_length_m*h
                    _, x, _ = p.at_mmf(mmf, x, dt)
                    self.assertAlmostEqual(m.polarization_t(x), j, delta=1e-12)
                    hysteresis += volume*m.pinning_a_m*abs(dj)
                    viscous += volume*m.viscosity_a_s_per_m_t*dj*dj/dt
                self.assertAlmostEqual(hysteresis/(4*volume*m.pinning_a_m*amplitude), 1, delta=1e-11)
                # Integral eta*(dJ/dt)^2 over one sine period = eta*pi*omega*Jpk^2.
                expected_viscous = volume*m.viscosity_a_s_per_m_t*2*math.pi**2*frequency*amplitude**2
                self.assertAlmostEqual(viscous/expected_viscous, 1, delta=4e-6)
                results[frequency, amplitude] = (hysteresis, viscous)
        self.assertAlmostEqual(results[2500, .1][0]/results[500, .1][0], 1, delta=1e-11)
        self.assertAlmostEqual(results[2500, .1][1]/results[500, .1][1], 5, delta=1e-10)
        self.assertAlmostEqual(results[500, .1][1]/results[500, .05][1], 4, delta=1e-10)


class CoupledMaterialTests(unittest.TestCase):
    def setUp(self):
        self.c = replace(Circuit(), amplifier_input_ohm=1000, separate_input_ohm=1000)

    def test_virgin_geometry_matches_full_linear_matrix(self):
        for shared in (0, .2, .8):
            for polarity in (-1, 1):
                c = replace(self.c, shared_permeance_fraction=shared)
                model = from_circuit(c, 10e-6, polarity)
                for a, b in zip(model.reversible_inductance().rows(), c.network(10e-6, polarity).inductance.rows()):
                    for x, y in zip(a, b):
                        self.assertAlmostEqual(x, y, delta=1e-16)
        model = from_circuit(self.c, 10e-6, -1)
        changed = from_circuit(self.c, 10e-6, -1, Material(reversible_relative_permeability=100))
        self.assertEqual(model.paths[0].core_length_m, changed.paths[0].core_length_m)
        self.assertLess(changed.reversible_inductance().lp_h, model.reversible_inductance().lp_h)

    def test_coupled_kirchhoff_and_full_energy_ledger(self):
        count = 0
        for polarity in (-1, 1):
            for shared in (0, .2):
                for topology in ("separate", "midpoint"):
                    model = from_circuit(replace(self.c, shared_permeance_fraction=shared),
                                         10e-6, polarity,
                                         Material(pinning_a_m=20, viscosity_a_s_per_m_t=.02))
                    old = model.demagnetized_state()
                    dt = 1/500/64
                    for k in range(160):
                        drive = 8*math.cos(2*math.pi*k/64)+.1
                        step = model.step(old, dt, drive, topology)
                        new = step.state
                        voltages = []
                        for i in range(3):
                            # Independently reconstruct flux linkages and all winding equations.
                            delta_linkage = model.leakage_h[i]*(new.currents_a[i]-old.currents_a[i])
                            delta_linkage += sum(p.turns[i]*(f-f0) for p, f, f0 in zip(
                                model.paths, new.fluxes_wb, old.fluxes_wb))
                            voltages.append(model.copper_ohm[i]*new.currents_a[i]+delta_linkage/dt)
                        self.assertAlmostEqual(drive, voltages[0]+model.source_ohm*new.currents_a[0], delta=1e-8)
                        for a, b in zip(voltages[1:], step.secondary_v):
                            self.assertAlmostEqual(a, b, delta=1e-8)
                        if topology == "separate":
                            for v, i, r in zip(step.secondary_v, new.currents_a[1:], model.separate_loads_ohm):
                                self.assertAlmostEqual(v+r*i, 0, delta=1e-9)
                        else:
                            self.assertAlmostEqual(step.secondary_v[0], step.secondary_v[1], delta=1e-9)
                            self.assertAlmostEqual(sum(new.currents_a[1:])+step.secondary_v[0]/model.midpoint_load_ohm,
                                                   0, delta=1e-10)
                        for p, f, x, x0 in zip(model.paths, new.fluxes_wb, new.reduced_fields, old.reduced_fields):
                            j, j0 = p.material.polarization_t(x), p.material.polarization_t(x0)
                            h = (f/p.area_m2-j)/MU0
                            force = sum(n*i for n, i in zip(p.turns, new.currents_a))
                            self.assertAlmostEqual(force, p.gap_reluctance_a_per_wb*f+p.core_length_m*h, delta=1e-8)
                            residual = h-p.material.knee_a_m*x-p.material.viscosity_a_s_per_m_t*(j-j0)/dt
                            if abs(j-j0) > 1e-12:
                                self.assertAlmostEqual(residual, math.copysign(p.material.pinning_a_m, j-j0), delta=1e-6)
                            else:
                                self.assertLessEqual(abs(residual), p.material.pinning_a_m+1e-6)
                        self.assertGreaterEqual(model.energy_j(new), 0)
                        for value in (step.resistive_loss_j, step.hysteresis_loss_j,
                                      step.viscous_loss_j, step.numerical_loss_j):
                            self.assertGreaterEqual(value, -1e-14)
                        self.assertLess(abs(step.balance_error_j), 1e-12*max(1, abs(step.source_work_j)))
                        old = new
                        count += 1
        self.assertEqual(count, 1280)

    def test_small_signal_converges_to_independent_linear_reference(self):
        for topology in ("separate", "midpoint"):
            model = from_circuit(self.c, 10e-6, -1)
            n = replace(self.c.network(10e-6, -1), drive_v_rms=1e-3)
            currents, voltages = reference(n, topology)
            expected = (*currents, *voltages)
            errors, numerical_losses = [], []
            for steps in (64, 128, 256):
                period = periodic_response(model, topology, 2500, 1e-3, steps)
                actual = (*period.current_phasors_a(), *period.voltage_phasors_v())
                errors.append(max(abs(a-b)/abs(b) for a, b in zip(actual, expected)))
                numerical_losses.append(sum(s.numerical_loss_j for s in period.samples))
                self.assertTrue(all(s.hysteresis_loss_j == s.viscous_loss_j == 0 for s in period.samples))
            self.assertLess(errors[-1], .012)
            for series in (errors, numerical_losses):
                self.assertLess(series[1], .52*series[0])
                self.assertLess(series[2], .52*series[1])

    def test_viscous_small_signal_matches_complex_permeability_without_pinning(self):
        # Independent linearization of the ODE, not a phenomenological phase shift:
        # mu(omega) = mu0 + 1/(Hk/Js + j*omega*eta).
        material = Material(viscosity_a_s_per_m_t=.02)
        model = from_circuit(self.c, 10e-6, -1, material)
        frequency, drive = 2500, 1e-3
        mu = MU0+1/(material.knee_a_m/material.saturation_polarization_t
                    + 2j*math.pi*frequency*material.viscosity_a_s_per_m_t)
        l = [[model.leakage_h[i] if i == j else 0 for j in range(3)] for i in range(3)]
        for p in model.paths:
            permeance = 1/(p.gap_reluctance_a_per_wb+p.core_length_m/(p.area_m2*mu))
            for i in range(3):
                for j in range(3):
                    l[i][j] += permeance*p.turns[i]*p.turns[j]
        # Scalar Schur-complement oracle accepts complex effective inductances.
        n = SimpleNamespace(inductance=SimpleNamespace(lp_h=l[0][0], l1_h=l[1][1], l2_h=l[2][2],
                            mp1_h=l[0][1], mp2_h=l[0][2], m12_h=l[1][2]),
                            frequency_hz=frequency, drive_v_rms=drive, source_z_ohm=model.source_ohm,
                            copper_ohm=model.copper_ohm, separate_loads_ohm=model.separate_loads_ohm,
                            midpoint_load_ohm=model.midpoint_load_ohm)
        for topology in ("separate", "midpoint"):
            currents, voltages = reference(n, topology)
            expected = (*currents, *voltages)
            period = periodic_response(model, topology, frequency, drive, 512)
            actual = (*period.current_phasors_a(), *period.voltage_phasors_v())
            self.assertLess(max(abs(a-b)/abs(b) for a, b in zip(actual, expected)), .007)
            self.assertGreater(sum(s.viscous_loss_j for s in period.samples), 0)
            self.assertEqual(sum(s.hysteresis_loss_j for s in period.samples), 0)

    def test_subthreshold_pinned_limit_is_vacuum_susceptibility(self):
        # This one-cell pinning model has no reversible domain-wall response
        # while J sticks. Its low-signal limit must not be called mu_i=2200.
        model = from_circuit(self.c, 10e-6, -1, Material(pinning_a_m=20))
        l = [[model.leakage_h[i] if i == j else 0 for j in range(3)] for i in range(3)]
        for p in model.paths:
            permeance = 1/(p.gap_reluctance_a_per_wb+p.core_length_m/(p.area_m2*MU0))
            for i in range(3):
                for j in range(3):
                    l[i][j] += permeance*p.turns[i]*p.turns[j]
        n = replace(self.c.network(10e-6, -1), drive_v_rms=1e-4,
                    inductance=Inductance(l[0][0], l[1][1], l[2][2], l[0][1], l[0][2], l[1][2]))
        for topology in ("separate", "midpoint"):
            period = periodic_response(model, topology, 2500, 1e-4, 256)
            self.assertTrue(all(x == 0 for s in period.samples for x in s.state.reduced_fields))
            currents, voltages = reference(n, topology)
            actual = (*period.current_phasors_a(), *period.voltage_phasors_v())
            self.assertLess(max(abs(a-b)/abs(b) for a, b in zip(actual, (*currents, *voltages))), .02)

    def test_nonlinear_convergence_with_pinning_and_viscosity(self):
        model = from_circuit(self.c, 10e-6, -1, Material(pinning_a_m=20, viscosity_a_s_per_m_t=.02))
        for topology in ("separate", "midpoint"):
            periods = [periodic_response(model, topology, 500, 5, n) for n in (64, 128, 256)]
            voltage_errors = [abs(a.voltage_phasors_v()[0]-b.voltage_phasors_v()[0])
                              for a, b in zip(periods, periods[1:])]
            self.assertLess(voltage_errors[1], .65*voltage_errors[0])
            losses = [sum(s.numerical_loss_j for s in p.samples) for p in periods]
            self.assertLess(losses[1], .6*losses[0])
            self.assertLess(losses[2], .6*losses[1])
            for p in periods:
                self.assertLess(abs(sum(s.balance_error_j for s in p.samples)), 1e-11)

    def test_amplitude_and_frequency_change_saturation_and_harmonics(self):
        model = from_circuit(self.c, 10e-6, -1)
        data = []
        for frequency, drive in ((500, .01), (500, 8), (2500, 8)):
            period = periodic_response(model, "separate", frequency, drive, 256)
            data.append(summary(period, model, "separate", frequency, drive))
        small, saturated, faster = data
        self.assertLess(small["primary_h3_over_h1"], 1e-5)
        self.assertGreater(saturated["primary_h3_over_h1"], .05)
        self.assertGreater(saturated["peak_path_b_t"], model.paths[0].material.saturation_polarization_t)
        self.assertLess(faster["peak_path_b_t"], .5*saturated["peak_path_b_t"])
        self.assertLess(faster["primary_h3_over_h1"], saturated["primary_h3_over_h1"])

    def test_signed_midpoint_null_and_primary_backreaction_survive_material(self):
        material = Material(pinning_a_m=20, viscosity_a_s_per_m_t=.02)
        center_model = from_circuit(self.c, 0, -1, material)
        center = periodic_response(center_model, "midpoint", 2500, 1, 128)
        self.assertLess(max(abs(s.secondary_v[0]) for s in center.samples), 1e-10)
        self.assertGreater(abs(center.current_phasors_a()[1]), .01)
        left_model = from_circuit(self.c, -10e-6, -1, material)
        right_model = from_circuit(self.c, 10e-6, -1, material)
        left = periodic_response(left_model, "midpoint", 2500, 1, 128)
        right = periodic_response(right_model, "midpoint", 2500, 1, 128)
        self.assertLess(abs(left.voltage_phasors_v()[0]+right.voltage_phasors_v()[0]), 1e-10)
        separate = periodic_response(right_model, "separate", 2500, 1, 128)
        self.assertGreater(abs(right.current_phasors_a()[0]), 2*abs(separate.current_phasors_a()[0]))

    def test_resume_retains_history_and_unforced_relaxation_is_passive(self):
        model = from_circuit(self.c, 10e-6, -1, Material(pinning_a_m=20))
        state = model.demagnetized_state()
        for _ in range(40):
            state = model.step(state, 1e-4, 1, "midpoint").state
        prepared = state
        first = model.step(prepared, 1e-4, 0, "midpoint")
        self.assertEqual(first, model.step(prepared, 1e-4, 0, "midpoint"))
        self.assertNotEqual(first.state, model.step(model.demagnetized_state(), 1e-4, 0, "midpoint").state)
        for _ in range(400):
            step = model.step(state, 1e-4, 0, "midpoint")
            self.assertLessEqual(step.stored_change_j, 1e-14)
            state = step.state
        self.assertLess(max(abs(i) for i in state.currents_a), 1e-7)
        self.assertGreater(max(abs(x) for x in state.reduced_fields), .01)
        # Continuing with a new excitation takes this state as-is.
        continued = periodic_response(model, "midpoint", 500, .1, 64, initial_state=state)
        self.assertGreater(continued.samples[0].state.time_s, state.time_s)

    def test_open_short_and_unsettled_trace_are_explicit(self):
        model = from_circuit(self.c, 0, -1)
        for load in (None, 0):
            altered = replace(model, separate_loads_ohm=(load, load), midpoint_load_ohm=load)
            for topology in ("separate", "midpoint"):
                s = altered.step(altered.demagnetized_state(), 1e-5, 1, topology)
                self.assertLess(abs(s.balance_error_j), 1e-12)
                if load is None and topology == "separate":
                    self.assertEqual(s.state.currents_a[1:], (0.0, 0.0))
                if load == 0:
                    self.assertLess(max(abs(v) for v in s.secondary_v), 1e-12)
        opened = replace(model, midpoint_load_ohm=None)
        s = opened.step(opened.demagnetized_state(), 1e-5, 1, "midpoint")
        self.assertGreater(abs(s.state.currents_a[1]), 1e-4)
        with self.assertRaisesRegex(ArithmeticError, "not periodic"):
            periodic_response(model, "midpoint", 2500, 1, 64, max_cycles=2)

    def test_waveform_csv_contains_instantaneous_signed_data(self):
        model = from_circuit(self.c, 10e-6, -1)
        period = periodic_response(model, "midpoint", 500, .1, 64)
        rows = list(waveform(period, model))
        buffer = io.StringIO()
        writer = csv.DictWriter(buffer, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
        loaded = list(csv.DictReader(io.StringIO(buffer.getvalue())))
        self.assertEqual(len(loaded), 64)
        voltages = [float(row["secondary_1_v"]) for row in loaded]
        self.assertLess(min(voltages), 0)
        self.assertGreater(max(voltages), 0)
        self.assertEqual(float(loaded[-1]["path_0_j_t"]), rows[-1]["path_0_j_t"])

    def test_invalid_material_geometry_state_and_noncausal_impedance(self):
        for kwargs in ({"saturation_polarization_t": 0}, {"reversible_relative_permeability": 1},
                       {"pinning_a_m": -1}, {"viscosity_a_s_per_m_t": float("nan")}):
            with self.assertRaises(ValueError):
                Material(**kwargs)
        with self.assertRaisesRegex(ValueError, "causal"):
            from_circuit(replace(self.c, source_reactance_ohm=1), 0, -1)
        with self.assertRaises(ValueError):
            Path((1, 2), 1e6, 3e-5, .025, Material())
        model = from_circuit(self.c, 0, -1)
        for kwargs in ({"source_ohm": 1j}, {"separate_loads_ohm": (-1, 1000)}):
            with self.assertRaises(ValueError):
                replace(model, **kwargs)
        for dt, drive in ((0, 1), (-1, 1), (1e-5, float("nan"))):
            with self.assertRaises(ValueError):
                model.step(model.demagnetized_state(), dt, drive, "midpoint")
        with self.assertRaises(ValueError):
            model.step(replace(model.demagnetized_state(), fluxes_wb=()), 1e-5, 1, "midpoint")


if __name__ == "__main__":
    unittest.main()
