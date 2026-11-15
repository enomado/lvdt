"""Passive linear three-winding circuit, RMS phasors, exp(+j*omega*t).

Terminal voltages and currents use the passive convention for every winding.
In midpoint mode both secondary voltages are M-R and currents flow M->R.
The matrix describes terminal polarity, including the sign of M12. It does
not specify a magnetic material, saturation, hysteresis or capacitance.
"""

from dataclasses import dataclass
import math


def finite_complex(value):
    return math.isfinite(value.real) and math.isfinite(value.imag)


def passive_impedance(value):
    if not finite_complex(value) or value.real < 0:
        raise ValueError("impedance must be finite with nonnegative real part")


@dataclass(frozen=True)
class Inductance:
    lp_h: float
    l1_h: float
    l2_h: float
    mp1_h: float
    mp2_h: float
    m12_h: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()):
            raise ValueError("inductances must be finite")
        diagonal = (self.lp_h, self.l1_h, self.l2_h)
        if min(diagonal) < 0:
            raise ValueError("self inductances must be nonnegative")
        # All principal minors must be nonnegative, not just |k_ij| <= 1.
        # Normalize by each winding's L to avoid a unit/scale-dependent test.
        coupling = []
        for mutual, a, b in ((self.mp1_h, diagonal[0], diagonal[1]),
                             (self.mp2_h, diagonal[0], diagonal[2]),
                             (self.m12_h, diagonal[1], diagonal[2])):
            if a == 0 or b == 0:
                if mutual != 0:
                    raise ValueError("zero self inductance requires zero mutuals")
                coupling.append(0.0)
            else:
                coupling.append(mutual / math.sqrt(a) / math.sqrt(b))
        a, b, c = coupling
        # Tolerance admits roundoff at the positive-semidefinite boundary.
        if (max(abs(a), abs(b), abs(c)) > 1 + 1e-12
                or 1 + 2*a*b*c - a*a - b*b - c*c < -1e-12):
            raise ValueError("inductance matrix must be positive semidefinite")

    def rows(self):
        return ((self.lp_h, self.mp1_h, self.mp2_h),
                (self.mp1_h, self.l1_h, self.m12_h),
                (self.mp2_h, self.m12_h, self.l2_h))

    def oriented(self, signs):
        """Reverse winding terminals: L' = D L D, including secondary mutual."""
        if len(signs) != 3 or any(s not in (-1, 1) for s in signs):
            raise ValueError("three winding signs, each -1 or +1, required")
        p, a, b = signs
        return Inductance(self.lp_h, self.l1_h, self.l2_h,
                          p*a*self.mp1_h, p*b*self.mp2_h, a*b*self.m12_h)


@dataclass(frozen=True)
class Network:
    inductance: Inductance
    copper_ohm: tuple = (2.0, 20.0, 20.0)
    frequency_hz: float = 2500.0
    drive_v_rms: complex = 1.0
    source_z_ohm: complex = 1.0
    separate_loads_ohm: tuple = (1e6, 1e6)
    midpoint_load_ohm: complex | None = 1e6

    def __post_init__(self):
        if not math.isfinite(self.frequency_hz) or self.frequency_hz < 0:
            raise ValueError("frequency must be finite and nonnegative")
        if not finite_complex(self.drive_v_rms):
            raise ValueError("source voltage must be finite")
        if (len(self.copper_ohm) != 3 or any(
                not math.isfinite(r) or r < 0 for r in self.copper_ohm)):
            raise ValueError("three finite nonnegative copper resistances required")
        if len(self.separate_loads_ohm) != 2:
            raise ValueError("two separate secondary loads required")
        passive_impedance(self.source_z_ohm)
        for load in (*self.separate_loads_ohm, self.midpoint_load_ohm):
            # None means an open external load; zero is an ideal short.
            if load is not None:
                passive_impedance(load)

    def winding_impedance(self):
        jw = 2j * math.pi * self.frequency_hz
        return tuple(tuple(jw*l + (self.copper_ohm[i] if i == j else 0)
                           for j, l in enumerate(row))
                     for i, row in enumerate(self.inductance.rows()))


@dataclass(frozen=True)
class Solution:
    currents_a: tuple
    secondary_v: tuple

    def magnetic_energy_j(self, inductance):
        """Time-average stored magnetic energy for RMS phasors (not peak)."""
        return 0.5 * sum(self.currents_a[i].conjugate() * l * self.currents_a[j]
                         for i, row in enumerate(inductance.rows())
                         for j, l in enumerate(row)).real


def solve_dense(matrix, rhs):
    """Small complex MNA solve with scaled rows and partial pivoting.

    No diagonal regularization: a nonunique ideal circuit is an error rather
    than an invented current. Copper/source/load losses normally remove it.
    """
    a = []
    for row, value in zip(matrix, rhs):
        scale = max(abs(x) for x in row)
        if scale == 0:
            raise ValueError("singular circuit")
        a.append([x / scale for x in row] + [value / scale])
    n = len(a)
    for col in range(n):
        pivot = max(range(col, n), key=lambda i: abs(a[i][col]))
        if abs(a[pivot][col]) < 1e-14:
            raise ValueError("singular or ill-conditioned circuit")
        a[col], a[pivot] = a[pivot], a[col]
        for i in range(col + 1, n):
            factor = a[i][col] / a[col][col]
            for j in range(col + 1, n + 1):
                a[i][j] -= factor * a[col][j]
            a[i][col] = 0
    answer = [0j] * n
    for i in range(n - 1, -1, -1):
        answer[i] = (a[i][n] - sum(a[i][j] * answer[j]
                                  for j in range(i + 1, n))) / a[i][i]
    return answer


def termination_rows(separate_loads_ohm, midpoint_load_ohm, topology):
    """External equations for Ip,I1,I2,V1,V2, shared by AC and transient solves."""
    rows = []
    if topology == "separate":
        for k, load in enumerate(separate_loads_ohm):
            row = [0] * 5
            row[k + 1] = 1 if load is None else load
            row[k + 3] = 0 if load is None else 1
            rows.append(row)
    elif topology == "midpoint":
        rows.append([0, 0, 0, 1, -1])
        load = midpoint_load_ohm
        rows.append([0, 1, 1, 0, 0] if load is None else [0, load, load, 1, 0])
    else:
        raise ValueError("topology must be separate or midpoint")
    return rows


def solve_network(network, topology):
    """Solve Ip,I1,I2,V1,V2 together for 'separate' or 'midpoint'.

    Separate loads are each across their winding. Midpoint joins both external
    ends at R and both internal ends at M, with one load across M-R. The same
    Thevenin source drives the primary in both cases; its current is solved.
    """
    z = network.winding_impedance()
    matrix = [[z[0][0] + network.source_z_ohm, z[0][1], z[0][2], 0, 0],
              [z[1][0], z[1][1], z[1][2], -1, 0],
              [z[2][0], z[2][1], z[2][2], 0, -1]]
    matrix.extend(termination_rows(network.separate_loads_ohm, network.midpoint_load_ohm, topology))
    answer = solve_dense(matrix, [network.drive_v_rms, 0, 0, 0, 0])
    return Solution(tuple(answer[:3]), tuple(answer[3:]))
