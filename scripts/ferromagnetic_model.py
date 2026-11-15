"""Fixed-position lumped magnetic paths coupled to all three winding currents.

SI units; instantaneous real quantities. Backward Euler, with physical and
numerical dissipation reported separately. No fitted phase shift. The material
is an illustrative scalar energy/pinning law, not measured ferrite data.
See docs/MIDPOINT.md for equations, initialization and applicability.
"""

from dataclasses import dataclass
import math

from coupled_circuit import Inductance, solve_dense, termination_rows

MU0 = 4e-7 * math.pi


@dataclass(frozen=True)
class Material:
    saturation_polarization_t: float = 0.35
    reversible_relative_permeability: float = 2200.0
    pinning_a_m: float = 0.0
    viscosity_a_s_per_m_t: float = 0.0

    def __post_init__(self):
        if (not all(math.isfinite(v) for v in vars(self).values())
                or self.saturation_polarization_t <= 0
                or self.reversible_relative_permeability <= 1
                or self.pinning_a_m < 0 or self.viscosity_a_s_per_m_t < 0):
            raise ValueError("positive Js, mu_r > 1 and nonnegative losses required")

    @property
    def knee_a_m(self):
        return self.saturation_polarization_t / (
            MU0 * (self.reversible_relative_permeability - 1))

    def polarization_t(self, reduced_field):
        return self.saturation_polarization_t * math.tanh(reduced_field)

    def polarization_energy_j_m3(self, reduced_field):
        """U(J) = Hk Js [x tanh(x) - log(cosh(x))], x=atanh(J/Js).

        Store x rather than atanh(tanh(x)), which loses precision at saturation.
        The small-x expression avoids cancellation in log(cosh(x)).
        """
        x = abs(reduced_field)
        log_cosh = (math.log1p(2 * math.sinh(x / 2)**2) if x < 20 else
                    x + math.log1p(math.exp(-2*x)) - math.log(2))
        return self.knee_a_m * self.saturation_polarization_t * (
            x * math.tanh(x) - log_cosh)


@dataclass(frozen=True)
class Path:
    turns: tuple
    gap_reluctance_a_per_wb: float
    area_m2: float
    core_length_m: float
    material: Material

    def __post_init__(self):
        if (len(self.turns) != 3 or not all(math.isfinite(n) for n in self.turns)
                or not all(math.isfinite(v) and v > 0 for v in (
                    self.gap_reluctance_a_per_wb, self.area_m2, self.core_length_m))):
            raise ValueError("three finite turns and positive path geometry required")

    @property
    def reversible_permeance_h(self):
        return 1 / (self.gap_reluctance_a_per_wb + self.core_length_m / (
            self.area_m2 * MU0 * self.material.reversible_relative_permeability))

    def at_mmf(self, mmf_a, old_reduced_field, dt_s):
        """Implicit return mapping, including sticking and both slip directions.

        H = F/a - r J, with a = length + mu0 Rgap A. Sliding solves
        H - Hk*x = Hc*sign(dJ) + eta*dJ/dt. The scalar equation is strictly
        monotone; safeguarded Newton never projects J outside (-Js,Js).
        Returns flux, x, and differential permeance d(flux)/dF.
        """
        m = self.material
        a = self.core_length_m + MU0*self.gap_reluctance_a_per_wb*self.area_m2
        r = self.gap_reluctance_a_per_wb*self.area_m2 / a
        old_j = m.polarization_t(old_reduced_field)
        force = mmf_a/a - r*old_j - m.knee_a_m*old_reduced_field
        if m.pinning_a_m > 0 and abs(force) <= m.pinning_a_m:
            x, dj_df = old_reduced_field, 0.0
        else:
            sign = 1 if force >= 0 else -1
            q = r + m.viscosity_a_s_per_m_t/dt_s
            target = mmf_a/a - sign*m.pinning_a_m + (
                m.viscosity_a_s_per_m_t/dt_s*old_j)
            bound = q*m.saturation_polarization_t
            lo, hi = (target-bound)/m.knee_a_m, (target+bound)/m.knee_a_m
            x = max(lo, min(hi, old_reduced_field))
            for _ in range(100):
                tangent_j = m.saturation_polarization_t * (1-math.tanh(x)**2)
                residual = q*m.polarization_t(x) + m.knee_a_m*x - target
                if abs(residual) <= 2e-14 * max(1, abs(target)):
                    break
                if residual > 0:
                    hi = x
                else:
                    lo = x
                candidate = x - residual/(m.knee_a_m + q*tangent_j)
                x = candidate if lo < candidate < hi else (lo+hi)/2
            else:
                raise ArithmeticError("magnetic return mapping did not converge")
            tangent_j = m.saturation_polarization_t * (1-math.tanh(x)**2)
            dj_df = tangent_j / (a*(m.knee_a_m + q*tangent_j))
        j = m.polarization_t(x)
        h = mmf_a/a - r*j
        flux = self.area_m2*(MU0*h+j)
        tangent = self.area_m2*(MU0/a + (1-MU0*r)*dj_df)
        return flux, x, tangent

    def energy_j(self, flux_wb, reduced_field):
        b = flux_wb/self.area_m2
        j = self.material.polarization_t(reduced_field)
        return (0.5*self.gap_reluctance_a_per_wb*flux_wb**2
                + self.area_m2*self.core_length_m*(
                    (b-j)**2/(2*MU0)
                    + self.material.polarization_energy_j_m3(reduced_field)))


@dataclass(frozen=True)
class State:
    time_s: float
    currents_a: tuple
    fluxes_wb: tuple
    reduced_fields: tuple


@dataclass(frozen=True)
class Step:
    state: State
    drive_v: float
    secondary_v: tuple
    source_work_j: float
    resistive_loss_j: float
    hysteresis_loss_j: float
    viscous_loss_j: float
    numerical_loss_j: float
    stored_change_j: float

    @property
    def balance_error_j(self):
        return (self.source_work_j - self.resistive_loss_j - self.hysteresis_loss_j
                - self.viscous_loss_j - self.numerical_loss_j - self.stored_change_j)


@dataclass(frozen=True)
class Model:
    paths: tuple
    leakage_h: tuple
    copper_ohm: tuple
    source_ohm: float
    separate_loads_ohm: tuple
    midpoint_load_ohm: float | None

    def __post_init__(self):
        if (not self.paths or len(self.leakage_h) != 3 or len(self.copper_ohm) != 3
                or len(self.separate_loads_ohm) != 2):
            raise ValueError("paths, three windings and two separate loads required")
        # No conversion of a single-frequency complex Z into a causal model.
        values = (*self.leakage_h, *self.copper_ohm, self.source_ohm,
                  *(r for r in (*self.separate_loads_ohm, self.midpoint_load_ohm)
                    if r is not None))
        if any(not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0
               for v in values):
            raise ValueError("transient model accepts real nonnegative R/L only")

    def demagnetized_state(self):
        """Explicit virgin state, not a reset at each period or drive change."""
        return State(0.0, (0.0,)*3, (0.0,)*len(self.paths), (0.0,)*len(self.paths))

    def reversible_inductance(self):
        """Zero-pinning, zero-viscosity tangent; not pinned-state permeability."""
        rows = [[self.leakage_h[i] if i == j else 0 for j in range(3)]
                for i in range(3)]
        for p in self.paths:
            for i in range(3):
                for j in range(3):
                    rows[i][j] += p.reversible_permeance_h*p.turns[i]*p.turns[j]
        return Inductance(rows[0][0], rows[1][1], rows[2][2],
                          rows[0][1], rows[0][2], rows[1][2])

    def energy_j(self, state):
        return (sum(0.5*l*i*i for l, i in zip(self.leakage_h, state.currents_a))
                + sum(p.energy_j(f, x) for p, f, x in zip(
                    self.paths, state.fluxes_wb, state.reduced_fields)))

    def _system(self, old, dt, drive, topology, values):
        currents, voltages = values[:3], values[3:]
        path_values = []
        for p, x in zip(self.paths, old.reduced_fields):
            mmf = sum(n*i for n, i in zip(p.turns, currents))
            path_values.append(p.at_mmf(mmf, x, dt))
        differential_l = [[self.leakage_h[i] if i == j else 0 for j in range(3)]
                          for i in range(3)]
        for p, (_, _, tangent) in zip(self.paths, path_values):
            for i in range(3):
                for j in range(3):
                    differential_l[i][j] += tangent*p.turns[i]*p.turns[j]
        residual, jacobian, scales = [], [], []
        for i in range(3):
            resistance = self.copper_ohm[i] + (self.source_ohm if i == 0 else 0)
            terms = [resistance*currents[i], self.leakage_h[i]*(
                currents[i]-old.currents_a[i])/dt]
            terms.extend(p.turns[i]*(pv[0]-f)/dt for p, pv, f in zip(
                self.paths, path_values, old.fluxes_wb))
            terms.append(-drive if i == 0 else -voltages[i-1])
            residual.append(sum(terms))
            scales.append(max(1, sum(abs(v) for v in terms)))
            row = [l/dt for l in differential_l[i]] + [0, 0]
            row[i] += resistance
            if i > 0:
                row[i+2] = -1
            jacobian.append(row)
        jacobian.extend(termination_rows(self.separate_loads_ohm, self.midpoint_load_ohm, topology))
        for row in jacobian[3:]:
            residual.append(sum(a*v for a, v in zip(row, values)))
            scales.append(max(1, sum(abs(a*v) for a, v in zip(row, values))))
        return residual, jacobian, path_values, scales

    def step(self, old, dt_s, drive_v, topology):
        if not math.isfinite(dt_s) or dt_s <= 0 or not math.isfinite(drive_v):
            raise ValueError("finite positive dt and finite instantaneous drive required")
        if (len(old.currents_a) != 3 or len(old.fluxes_wb) != len(self.paths)
                or len(old.reduced_fields) != len(self.paths)
                or not all(math.isfinite(v) for v in (
                    old.time_s, *old.currents_a, *old.fluxes_wb, *old.reduced_fields))):
            raise ValueError("state must have the model's dimensions and finite values")
        values = [*old.currents_a, 0.0, 0.0]
        for _ in range(60):
            residual, jac, path_values, scales = self._system(
                old, dt_s, drive_v, topology, values)
            error = max(abs(r)/s for r, s in zip(residual, scales))
            if error < 2e-11:
                break
            delta = solve_dense(jac, [-r for r in residual])
            # Pinning switches and saturation can cross several tangent regimes.
            # Backtracking is only a nonlinear solve, not a material relaxation.
            for backtrack in range(30):
                candidate = [v + 0.5**backtrack*d.real for v, d in zip(values, delta)]
                trial, _, _, _ = self._system(old, dt_s, drive_v, topology, candidate)
                if max(abs(r)/s for r, s in zip(trial, scales)) < error:
                    values = candidate
                    break
            else:
                raise ArithmeticError("coupled magnetic Newton line search failed")
        else:
            raise ArithmeticError("coupled magnetic Newton did not converge")
        state = State(old.time_s+dt_s, tuple(values[:3]),
                      tuple(p[0] for p in path_values), tuple(p[1] for p in path_values))
        numerical = sum(0.5*l*(a-b)**2 for l, a, b in zip(
            self.leakage_h, state.currents_a, old.currents_a))
        hysteresis, viscous = 0.0, 0.0
        for p, f, f0, x, x0 in zip(self.paths, state.fluxes_wb, old.fluxes_wb,
                                 state.reduced_fields, old.reduced_fields):
            m = p.material
            j, j0 = m.polarization_t(x), m.polarization_t(x0)
            dj = j-j0
            dh = ((f-f0)/p.area_m2-dj)/MU0
            du = m.polarization_energy_j_m3(x)-m.polarization_energy_j_m3(x0)
            volume = p.area_m2*p.core_length_m
            hysteresis += volume*m.pinning_a_m*abs(dj)
            viscous += volume*m.viscosity_a_s_per_m_t*dj*dj/dt_s
            numerical += (0.5*p.gap_reluctance_a_per_wb*(f-f0)**2
                          + volume*(0.5*MU0*dh*dh + m.knee_a_m*x*dj-du))
        resistance = self.source_ohm*values[0]**2 + sum(
            r*i*i for r, i in zip(self.copper_ohm, state.currents_a))
        # External load power by passive port convention; also valid at open/short.
        resistance -= sum(v*i for v, i in zip(values[3:], values[1:3]))
        return Step(state, drive_v, tuple(values[3:]), dt_s*drive_v*values[0],
                    dt_s*resistance, hysteresis, viscous, numerical,
                    self.energy_j(state)-self.energy_j(old))


def from_circuit(circuit, displacement_m, polarity, material=Material()):
    """Preserve the linear study's virgin permeances, not its real-world status.

    Core length is chosen to match the old assumed Rcore at initial mu. The
    shared path has scaled reluctances and length, the same assumed area.
    Changing material later must not silently change this geometry.
    """
    if polarity not in (-1, 1):
        raise ValueError("polarity must be -1 or +1")
    if circuit.source_reactance_ohm != 0:
        raise ValueError("transient source reactance needs a causal RLC model")
    circuit.permeances(displacement_m)  # Validate position with the original contract.
    if circuit.core_reluctance_fraction <= 0:
        raise ValueError("nonzero core length requires positive core reluctance fraction")
    area = circuit.centre_area_m2
    a = (1/area + 1/circuit.return_area_m2)/MU0
    # Reference mu is fixed; varying the material keeps the geometry unchanged.
    length = circuit.core_reluctance_fraction*a*circuit.gap_m*area*MU0*2200
    np, ns = circuit.primary_turns_per_half, circuit.secondary_turns
    paths = [Path((np, ns, 0), a*(circuit.gap_m-displacement_m), area, length, material),
             Path((np, 0, polarity*ns), a*(circuit.gap_m+displacement_m), area, length, material)]
    if circuit.shared_permeance_fraction > 0:
        scale = circuit.shared_permeance_fraction
        paths.append(Path((2*np, ns, polarity*ns), a*circuit.gap_m/scale,
                          area, length/scale, material))
    return Model(tuple(paths), (circuit.primary_leak_h, circuit.secondary_leak_h,
                               circuit.secondary_leak_h),
                 (circuit.primary_ohm, circuit.secondary_ohm, circuit.secondary_ohm),
                 circuit.source_ohm, (circuit.separate_input_ohm, circuit.separate_input_ohm),
                 circuit.amplifier_input_ohm)
