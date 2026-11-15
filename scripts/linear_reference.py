"""Independent scalar linear oracle; no MNA solver or geometry code.

Closed-form secondary elimination followed by the primary Schur complement.
Intentionally small, for nonsingular finite-load cases. Production supports
ideal open/short limits too; tests check those against circuit identities.
"""

import math


def reference(network, topology):
    l = network.inductance
    jw = 2j * math.pi * network.frequency_hz
    zp = network.source_z_ohm + network.copper_ohm[0] + jw*l.lp_h
    z1 = network.copper_ohm[1] + jw*l.l1_h
    z2 = network.copper_ohm[2] + jw*l.l2_h
    m1, m2, m12 = jw*l.mp1_h, jw*l.mp2_h, jw*l.m12_h
    if topology == "separate":
        a, b = z1 + network.separate_loads_ohm[0], z2 + network.separate_loads_ohm[1]
        determinant = a*b - m12*m12
        t1 = (-b*m1 + m12*m2) / determinant
        t2 = (m12*m1 - a*m2) / determinant
    elif topology == "midpoint":
        load = network.midpoint_load_ohm
        determinant = z1*z2 - m12*m12 + load*(z1+z2-2*m12)
        t1 = (-z2*m1 + m12*m2 + load*(m2-m1)) / determinant
        t2 = (m12*m1 - z1*m2 + load*(m1-m2)) / determinant
    else:
        raise ValueError("unknown topology")
    ip = network.drive_v_rms / (zp + m1*t1 + m2*t2)
    i1, i2 = t1*ip, t2*ip
    if topology == "separate":
        v1, v2 = -network.separate_loads_ohm[0]*i1, -network.separate_loads_ohm[1]*i2
    else:
        v1 = v2 = (network.midpoint_load_ohm *
                   (m1*(z2-m12) + m2*(z1-m12)) / determinant * ip)
    return (ip, i1, i2), (v1, v2)
