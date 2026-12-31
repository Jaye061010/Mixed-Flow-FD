"""Steady-state diagrams, peak flows and the recovery bound in Table 2.

Run python -m mixedflow.theory --verify to cross-check the peaks in density space.
Only the Python standard library is needed here.
"""

import argparse
import csv
from functools import lru_cache
from math import exp, inf, sqrt

VF = 33.3             # IDM free speed, m/s
LENGTH = 5.0          # vehicle length, m
S0 = 2.0              # net gap at rest, m
TH, TC, TD = 1.5, 0.6, 1.1   # time gaps in seconds for IDM, CACC and ACC
GAP = LENGTH + S0
DT = TD - TC
KJ = 1000 / GAP       # jam density, veh/km/lane
P_LIST = tuple(i / 10 for i in range(11))
CAPS = (33.3, 16.67)  # speed limits, m/s


def availability(k, v, alpha=3.0):
    """Probability of a usable link, conditional on both vehicles being CAVs."""
    return 1 / (1 + exp(0.02 * k + 0.01 * v - alpha))


def human(v):
    """The IDM front-to-front spacing tends to infinity at free speed."""
    if v >= VF:
        return inf
    return LENGTH + (S0 + v * TH) / sqrt(1 - (v / VF)**4)


def spacing(v, k, p, case='D', alpha=3.0):
    """Mean spacing in metres. The cooperative share is a fraction of all cars."""
    if case == 'I':      # Ideal benchmark, even CAVs behind human drivers cooperate.
        cooperative = p
    elif case == 'P':    # Perfect links still require a CAV in front.
        cooperative = p * p
    elif case == 'D':    # Both the vehicle pair and the link must qualify.
        cooperative = p * p * availability(k, v, alpha)
    else:
        raise ValueError(f'Unknown following case: {case}')

    # Start every CAV in ACC, then subtract the spacing saved by CACC.
    cav = p * (GAP + TD * v) - cooperative * DT * v
    hdv = (1 - p) * human(v) if p < 1 else 0.0  # Avoid 0 * infinity at p = 1.
    return cav + hdv


def density(v, p, case='D', alpha=3.0):
    """Solve k H(k, v) = 1000. Only case D feeds density back into H."""
    k = 0.0
    for _ in range(40):
        updated = 1000 / spacing(v, k, p, case, alpha)
        if abs(updated - k) < 1e-11:
            return updated
        k = updated
    raise ArithmeticError(f'Density did not converge at v={v}, p={p}, case={case}')


def flux(k, p, case='D', cap=VF, alpha=3.0):
    """Return flow in veh/h/lane, or NaN outside the diagram."""
    if not (0 <= k <= KJ and 0 <= p <= 1):
        return float('nan')

    # At low density the available space allows everyone to travel at the limit.
    hi = min(cap, VF)
    if k <= density(hi, p, case, alpha):
        return 3.6 * k * hi

    lo = 0.0
    for _ in range(50):
        v = (lo + hi) / 2
        if k * spacing(v, k, p, case, alpha) < 1000:
            lo = v
        else:
            hi = v
    return 3.6 * k * (lo + hi) / 2


@lru_cache(maxsize=16384)
def peak(p, case='D', cap=VF, alpha=3.0):
    """Return (capacity, critical density, critical speed) for one case."""
    if not 0 <= p <= 1 or cap <= 0:
        raise ValueError('Expected 0 <= p <= 1 and a positive speed limit')
    limit = min(cap, VF)

    def at_speed(v):
        k = density(v, p, case, alpha)
        return 3.6 * k * v, k, v

    # Include the exact endpoint. On the slower roads the peak is often there.
    steps = 200
    samples = [at_speed(i * limit / steps) for i in range(steps)]
    samples.append(at_speed(limit))
    best = max(samples)

    # Refine each local maximum bracketed by the coarse sweep.
    for i in range(1, steps):
        if samples[i][0] < max(samples[i - 1][0], samples[i + 1][0]):
            continue
        lo, hi = samples[i - 1][2], samples[i + 1][2]
        for _ in range(50):
            left, right = (2 * lo + hi) / 3, (lo + 2 * hi) / 3
            if at_speed(left)[0] < at_speed(right)[0]:
                lo = left
            else:
                hi = right
        best = max(best, at_speed((lo + hi) / 2))
    return best


def bound(p, cap=VF, alpha=3.0):
    """Compute the recovery ceiling from the ideal peak alone."""
    qi, _, vi = peak(p, 'I', cap)

    # Switching from I to P adds the same headway A at every positive speed.
    # The minimizing speed stays at vi, so no second peak search is needed.
    A = p * (1 - p) * DT
    qp = 3600 / (3600 / qi + A)
    kp = qp / (3.6 * vi)
    r_ref = availability(kp, vi, alpha)
    C = p * p * (1 - r_ref) * DT
    upper = (C / (A + C)) * (qp / qi) if A + C > 0 else None
    return qp, kp, r_ref, C, upper


def split(p, cap=VF, alpha=3.0):
    """Separate the headway loss due to HDV leaders (A) from link loss (B)."""
    qi, _, vi = peak(p, 'I', cap)
    qp, kp, vp = peak(p, 'P', cap)
    qd, kd, vd = peak(p, 'D', cap, alpha)
    A = p * (1 - p) * DT
    B = 3600 / qd - 3600 / qp

    # D and P can peak at different speeds. Evaluate D at both speeds to
    # bracket B, then check the looser bound obtained from I alone.
    def link_delay(v):
        k = density(v, p, 'D', alpha)
        return p * p * DT * (1 - availability(k, v, alpha))

    lower = link_delay(vd)
    upper = link_delay(vp)
    qp_ref, kp_ref, r_ref, C, eta_max = bound(p, cap, alpha)
    assert abs((3600 / qp - 3600 / qi) - A) < 1e-9 and abs(vi - vp) < 1e-4
    assert abs(qp_ref - qp) < 1e-6 and abs(kp_ref - kp) < 1e-4
    assert lower - 1e-8 <= B <= upper + 1e-8 and upper <= C + 1e-8
    assert qi + 1e-8 >= qp and qp + 1e-8 >= qd
    assert abs(flux(kd, p, 'D', cap, alpha) - qd) < 1e-6

    # With no loss there is no fraction to recover. Leave that CSV cell blank.
    ratio = (qp - qd) / (qi - qd) if qi > qd else None
    if p > 0:
        assert abs(ratio - B / (A + B) * qp / qi) < 1e-8
        assert 0 <= ratio <= eta_max + 1e-8 and eta_max <= p + 1e-8

    return dict(
        p=p, cap=cap, alpha=alpha, Q_I=qi, Q_P=qp, Q_D=qd, k_D=kd,
        v_I=vi, v_P=vp, v_D=vd, A_s=A, B_s=B, B_low=lower, B_high=upper,
        r_ref=r_ref, B_bound=C, recovery=ratio, recovery_bound=eta_max,
        ideal_gap=qi - qd, restored=qp - qd,
        link_gain_pct=100 * (qp / qd - 1), ideal_gap_pct=100 * (qi / qd - 1),
    )


def export_csv(path, data=None):
    """Write fractions in the recovery columns. Only the printed table uses %."""
    if data is None:
        data = [split(p, cap) for cap in CAPS for p in P_LIST]
    with open(path, 'w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


# Rounded reference triples (Q, k, v) for the 33.3 m/s road.
REFERENCE = {
    0.0: (1836.1, 27.2, 18.8),
    0.2: (1952.7, 27.8, 19.5),
    0.4: (2134.5, 28.9, 20.5),
    0.6: (2420.1, 30.6, 22.0),
    0.8: (2901.9, 33.0, 24.4),
    1.0: (4133.2, 34.5, 33.3),
}


def _density_from_pairs(speed, p, case):
    """Independently reconstruct each pair weight, then bisect in density."""
    lo, hi = 0.0, KJ
    for _ in range(48):
        k = (lo + hi) / 2
        r = availability(k, speed)
        cacc = {'I': p, 'P': p * p, 'D': p * p * r}[case]
        acc = {'I': 0.0, 'P': p * (1 - p), 'D': p * (1 - p) + p * p * (1 - r)}[case]
        hdv = (1 - p) * p + (1 - p)**2
        h = cacc * (7 + 0.6 * speed) + acc * (7 + 1.1 * speed) + hdv * human(speed)
        if k * h < 1000:
            lo = k
        else:
            hi = k
    return (lo + hi) / 2


def check():
    """Check the printed values, speed limits and the pair-weight calculation."""
    for p, target in REFERENCE.items():
        assert tuple(round(x, 1) for x in peak(p)) == target
    for p in P_LIST:
        for case in 'IPD':
            for cap in CAPS:
                q, k, v = peak(p, case, cap)
                if cap == 16.67:
                    assert v == cap
                assert abs(flux(k, p, case, cap) - q) < 1e-6
            for speed in (0.01, 7.0, 16.0, 27.0, 33.2):
                expected = _density_from_pairs(speed, p, case)
                assert abs(density(speed, p, case) - expected) < 1e-8
    assert abs(peak(1.0, 'I')[0] - 3600 * VF / (GAP + TC * VF)) < 1e-7


def _flow_from_pairs(k, p, mode, cap):
    """For the optional audit, bypass both flux() and the fixed-point solver."""
    def excess_space(v):
        r = availability(k, v)
        c = GAP + TC * v
        d = GAP + TD * v
        h = (1 - p) * human(v) if p < 1 else 0.0
        if mode == 'I':
            h += p * c
        elif mode == 'P':
            h += p * p * c + p * (1 - p) * d
        else:
            h += p * p * (r * c + (1 - r) * d) + p * (1 - p) * d
        return k * h - 1000

    if excess_space(cap) <= 0:
        return 3.6 * k * cap
    lo, hi = 0.0, cap
    for _ in range(52):
        v = (lo + hi) / 2
        if excess_space(v) < 0:
            lo = v
        else:
            hi = v
    return 3.6 * k * (lo + hi) / 2


def _peak_from_density(p, mode, cap):
    def flow(k):
        return _flow_from_pairs(k, p, mode, cap)

    grid = [KJ * i / 300 for i in range(1, 300)]
    i = max(range(len(grid)), key=lambda j: flow(grid[j]))
    lo, hi = grid[i - 1], grid[i + 1]
    for _ in range(62):
        left, right = (2 * lo + hi) / 3, (lo + 2 * hi) / 3
        if flow(left) < flow(right):
            lo = left
        else:
            hi = right
    return flow((lo + hi) / 2)


def verify():
    """Check the speed-based peaks in density space, then probe the bound."""
    for cap in CAPS:
        differences = []
        for p in P_LIST:
            for mode in 'IPD':
                expected = _peak_from_density(p, mode, cap)
                differences.append(abs(expected - peak(p, mode, cap)[0]))
        assert max(differences) < 1e-5
        print('Speed limit:', cap, 'max discrepancy (veh/h)', max(differences))
        samples = [split(j / 200, cap) for j in range(1, 201)]
        gap, p = max((s['recovery_bound'] - s['recovery'], s['p']) for s in samples)
        print('Maximum upper-bound gap (percentage points), p:', 100 * gap, p)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', help='Write both speed limits to this CSV file')
    parser.add_argument('--verify', action='store_true', help='Run the slower independent peak search')
    args = parser.parse_args()

    check()
    if args.verify:
        verify()

    rows = []
    for cap in CAPS:
        print(f'u = {cap} m/s   p      Q0      Q1       Q      k*      v*'
              '   A(ms)   B(ms)     gap    gain    eta%  bound%')
        for p in P_LIST:
            s = split(p, cap)
            rows.append(s)
            line = (s['Q_I'], s['Q_P'], s['Q_D'], s['k_D'], s['v_D'],
                    1000 * s['A_s'], 1000 * s['B_s'], s['ideal_gap'], s['restored'])
            fractions = (s['recovery'], s['recovery_bound'])
            percentages = ''.join(f'{x * 100:8.3f}' if x is not None else '       -' for x in fractions)
            print(f'{p:15.2f}' + ''.join(f'{x:8.2f}' for x in line) + percentages)
    if args.csv:
        export_csv(args.csv, rows)


if __name__ == '__main__':
    main()
