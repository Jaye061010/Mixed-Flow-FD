"""Fit the eight diagrams in Table 3 and score them on held-out SUMO runs.

Run python -m mixedflow.compare --save from the project root.
See docs/model-comparison.md for the equations, units and fitting protocol.
"""

import argparse
from math import comb
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

from .theory import GAP, KJ, LENGTH, P_LIST, S0, TC, TD, TH, VF

ROOT = Path(__file__).resolve().parents[2]
ROADS = ('YTDJ', 'RML', 'XAM-N6', 'highD58')
# Number of lanes in the observation section and speed limit downstream (m/s).
# Both merges narrow to three lanes.
MERGES = {'YTDJ': (5, 16.67), 'RML': (4, 22.22)}
TRAIN = (101, 202, 303)
TEST = tuple(101 * j for j in range(4, 19))

# Keep the paper's CSV labels. 三角形 is the triangular diagram.
CLASSIC = ('Greenshields', 'Underwood', '三角形')
MIXED = ('Qin17', 'QW19', 'Jiang23', 'Yu24', 'D')
ALL = CLASSIC + MIXED


def sample(d, seeds):
    """Select whole runs by seed. Each has 168 intervals, six for warm-up."""
    runs = d[d.seed.isin(seeds)].copy()
    assert set(runs.scene) == set(ROADS)
    assert set(runs.p) == set(P_LIST)
    assert set(runs.seed) == set(seeds)
    assert len(runs) == len(ROADS) * len(P_LIST) * len(seeds) * 168

    key = ['scene', 'p', 'seed']
    assert not runs.duplicated(key + ['start_s']).any()
    assert runs.groupby(key).size().eq(168).all()
    assert set(runs.start_s) == set(range(0, 1680, 10))
    assert (runs.end_s - runs.start_s == 10).all()
    assert runs['mode'].eq('D').all()
    assert not runs[['collision_veh', 'teleport', 'brake_steps']].to_numpy().any()

    # q uses distance travelled inside the section. Exit counts belong to Table 4.
    kept = runs[runs.start_s >= 60].copy()
    np.testing.assert_allclose(kept.q, 3600 * kept.D_m / (10 * kept.lane_m), rtol=1e-8)
    np.testing.assert_allclose(kept.k, 1000 * kept.T_s / (10 * kept.lane_m), rtol=1e-8)
    assert kept.k.between(0, KJ).all()
    return kept.reset_index(drop=True)


def conventional(name, k, u, w=0.0, kc=0.0, b=1.0, scene=None):
    """Direct flow formulas. Here u and w are in km/h and k in veh/km/lane."""
    lanes, downstream = MERGES.get(scene, (1, 0.0))
    limit = 3.6 * downstream
    if name == 'Greenshields':
        q = u * k * (1 - k / KJ)
        peak = limit * KJ / 4
    elif name == 'Underwood':
        q = u * k * np.exp(-k / kc)
        peak = limit * kc / np.e
    elif name == '三角形':
        q = np.minimum(u * k, w * (KJ - k))
        peak = limit * w * KJ / (limit + w)
    else:
        raise ValueError(f'Unknown conventional diagram: {name}')

    if downstream:
        q = np.minimum(q, 3 * b * peak / lanes)
    return q


def _link_probability(k, v):
    """Array equivalent of theory.availability at the paper's fixed coefficients."""
    return 1 / (1 + np.exp(-3.0 + 0.02 * k + 0.01 * v))


def spacing(name, v, k, p, T=TH, tc=TC, td=TD, tl=1.0):
    """Mean front-to-front spacing for one mixed diagram. Speeds are in m/s."""
    # Qin & Wang use a constant time gap for HDVs as well as CAVs.
    if name == 'QW19':
        return GAP + v * ((1 - p) * T + p * (1 - p) * td + p * p * tc)

    # The other four use the IDM equilibrium. At v = VF the floor keeps the
    # human term finite, so it still vanishes when p = 1.
    factor = np.sqrt(np.maximum(1.0 - (v / VF)**4, 1e-30))
    hdv = (1 - p) * (LENGTH + (S0 + v * T) / factor)

    if name == 'Qin17':
        return hdv + p * (GAP + v * tc)

    if name == 'Jiang23':
        # With E = 1 a platoon holds at most five cars. The finite sum also
        # works at p = 1, where every fifth CAV must start another platoon.
        after_hdv = p * (1 - p)
        after_full = p**6 / (1 + p + p**2 + p**3 + p**4)
        followers = p - after_hdv - after_full
        return (hdv + after_hdv * (GAP + td * v) + after_full * (GAP + tl * v)
                + followers * (GAP + tc * v))

    if name == 'Yu24':
        return hdv + p * GAP + v * (p * p * tc + (p - p * p) * td)

    if name == 'D':
        r = _link_probability(k, v)
        return hdv + p * (GAP + v * td) - p * p * r * v * (td - tc)

    raise ValueError(f'Unknown mixed diagram: {name}')


def density(name, v, p, par):
    """Map a speed grid to equilibrium density for each penetration rate."""
    h = spacing(name, v, np.zeros_like(v + p), p, **par)
    if name != 'D':
        return 1000 / h

    # D has H = base - delta * r(k,v). Recover the density-independent part
    # from H at k = 0, then use six Newton steps on k * H - 1000.
    delta = v * p * p * (par.get('td', TD) - par.get('tc', TC))
    base = h + delta / (1 + np.exp(-3.0 + 0.01 * v))
    k = 1000 / h
    for _ in range(6):
        r = _link_probability(k, v)
        h = base - delta * r
        derivative = h + 0.02 * k * delta * r * (1 - r)
        k -= (k * h - 1000) / derivative
    return k


def capacity(name, p, u, par):
    """Find each mixed diagram's downstream peak up to the posted limit u."""
    def flow(v):
        return 3.6 * v * density(name, v, p, par)

    lo = np.zeros_like(p)
    hi = np.full_like(p, u)
    for _ in range(52):
        left = (2 * lo + hi) / 3
        right = (lo + 2 * hi) / 3
        move_right = flow(left) < flow(right)
        lo = np.where(move_right, left, lo)
        hi = np.where(move_right, hi, right)
    return np.maximum(flow(u), flow((lo + hi) / 2))


def mixed(name, g, scene, u, b=1.0, **par):
    """Predict flow from the observed density. Solve each test row directly."""
    p = g.p.to_numpy()
    k = g.k.to_numpy()
    lo = np.zeros_like(k)
    hi = np.full_like(k, u)
    for _ in range(50):
        v = (lo + hi) / 2
        # Find the fastest feasible speed. The interval converges to u when
        # even the upper speed limit leaves room between vehicles.
        fits = k * spacing(name, v, k, p, **par) <= 1000
        lo = np.where(fits, v, lo)
        hi = np.where(fits, hi, v)
    q = 3.6 * k * (lo + hi) / 2

    if scene in MERGES:
        lanes, limit = MERGES[scene]
        rates, index = np.unique(p, return_inverse=True)
        peaks = capacity(name, rates, limit, par)
        q = np.minimum(q, 3 * b * peaks[index] / lanes)
    return q


def train_curve(name, g, scene):
    """Cache the row groups and speed grid used in repeated calibration calls."""
    rates, group_id = np.unique(g.p.to_numpy(), return_inverse=True)
    groups = [np.flatnonzero(group_id == i) for i in range(len(rates))]
    k = g.k.to_numpy()
    lanes, limit = MERGES.get(scene, (1, 0.0))

    # The sine grid puts finer steps near free speed. Include each posted
    # limit so the downstream maximum can occur at the endpoint.
    grid = VF * np.sin(np.linspace(0, np.pi / 2, 1537))
    v = np.unique(np.r_[grid, 16.67, 22.22, VF])

    def predict(u, b=1.0, **par):
        curves = density(name, v[None, :], rates[:, None], par)
        speed = np.empty_like(k)
        for i, rows in enumerate(groups):
            # Density falls as speed rises. np.interp needs increasing x.
            speed[rows] = np.interp(k[rows], curves[i, ::-1], v[::-1])
        q = 3.6 * k * np.minimum(speed, u)
        if limit:
            allowed = v <= limit
            peaks = (3.6 * curves[:, allowed] * v[allowed]).max(axis=1)
            q = np.minimum(q, 3 * b * peaks[group_id] / lanes)
        return q

    return predict


def _fit_ranges(name, scene, limit):
    """Each entry gives the lower bound, upper bound and first starting value."""
    if name in CLASSIC:
        speed = 3.6 * limit
        ranges = {'u': (1e-5, speed, 0.88 * speed)}
        if name == '三角形':
            ranges['w'] = (1e-5, 120.0, 20.0)
        if name == 'Underwood':
            ranges['kc'] = (0.1, KJ, 40.0)
    else:
        ranges = {
            'u': (1e-5, limit, 0.88 * limit),
            'T': (0.5 * TH, 1.5 * TH, TH),
            'tc': (0.5 * TC, 1.5 * TC, TC),
        }
        if name != 'Qin17':
            ranges['td'] = (0.5 * TD, 1.5 * TD, TD)
        if name == 'Jiang23':
            ranges['tl'] = (0.5, 1.5, 1.0)
    if scene in MERGES:
        ranges['b'] = (0.0, 1.0, 0.85)
    return ranges


def _starting_points(name, ranges, lower, upper, initial):
    """Try the paper's initial values and two alternatives for every model."""
    starts = [initial]
    for fraction, speed, reduction in [(0.35, 0.72, 0.96), (0.75, 0.98, 0.70)]:
        trial = lower + fraction * (upper - lower)
        trial[0] = speed * upper[0]
        if 'b' in ranges:
            trial[-1] = reduction
        starts.append(trial)

    # The published runs varied the *second* parameter of conventional
    # diagrams (w, kc or b). With only u, all three starts repeat the first.
    if name in CLASSIC:
        for fraction in (0.1, 0.45, 0.92):
            trial = initial.copy()
            if len(trial) > 1:
                trial[1] = lower[1] + fraction * (upper[1] - lower[1])
            starts.append(trial)
    return starts


def fit_group(name, g, scene):
    """Fit one conventional (road, p) group or all p values on one mixed road."""
    assert g.obs_limit.nunique() == 1
    limit = float(g.obs_limit.iloc[0])
    observed = g.q.to_numpy()

    if name in CLASSIC:
        k = g.k.to_numpy()

        def predict(**params):
            return conventional(name, k, scene=scene, **params)
    else:
        predict = train_curve(name, g, scene)

    ranges = _fit_ranges(name, scene, limit)
    lower, upper, initial = np.array(list(ranges.values())).T

    def unpack(values):
        params = dict(zip(ranges, values))
        # The solver may try a shorter ACC or leader time gap. Use the same
        # effective gaps in the residuals, the parameter file and prediction.
        for key in ('td', 'tl'):
            if key in params:
                params[key] = max(params['tc'], params[key])
        return params

    def residual(values):
        return predict(**unpack(values)) - observed

    trials = []
    for start in _starting_points(name, ranges, lower, upper, initial):
        fit = least_squares(
            residual, start, bounds=(lower, upper),
            ftol=1e-11, xtol=1e-11, gtol=1e-10, max_nfev=200,
        )
        trials.append(fit)

    best = min(trials, key=lambda trial: trial.cost)
    if not best.success:
        raise RuntimeError(f'{scene} {name}: {best.message}')

    params = unpack(best.x)
    if name in MIXED:
        # Check the training shortcut against the same solver used at test time.
        direct = mixed(name, g, scene, **params)
        assert np.max(abs(direct - predict(**params))) < 0.05
    return params


def calibrate(a):
    """Use only the three training seeds for all 152 sets of parameters."""
    assert set(a.seed) == set(TRAIN) and len(a) == 21384
    fits = []
    for scene in ROADS:
        print(f'Fitting {scene}', flush=True)
        road = a[a.scene == scene]
        for name in ALL:
            groups = road.groupby('p') if name in CLASSIC else [(None, road)]
            for p, g in groups:
                params = fit_group(name, g, scene)
                fits.append(dict(scene=scene, model=name, p=p, **params))
    return pd.DataFrame(fits)


def estimate(a, params):
    """Place predictions back in the original interval order."""
    out = a[['scene', 'seed', 'p', 'start_s', 'k', 'q']].copy()
    for fit in params.to_dict('records'):
        scene = fit.pop('scene')
        name = fit.pop('model')
        p = fit.pop('p')
        road = a[a.scene == scene]
        # Blank columns are parameters that this model does not use.
        values = {key: value for key, value in fit.items() if pd.notna(value)}
        if name in CLASSIC:
            group = road[road.p == p]
            pred = conventional(name, group.k.to_numpy(), scene=scene, **values)
        else:
            group = road
            pred = mixed(name, group, scene, **values)
        out.loc[group.index, name] = pred

    assert np.isfinite(out[list(ALL)].to_numpy()).all()
    return out


def scores(out):
    """Report per-road and pooled RMSE. R² uses the pooled observed mean."""
    errors = out[list(ALL)].sub(out.q, axis=0)**2
    table = np.sqrt(errors.groupby(out.scene).mean().loc[list(ROADS)].T)
    table.columns = ['YTDJ', 'RML', 'XAM-N6', 'highD 58']
    table['全部'] = np.sqrt(errors.mean())
    table['R²'] = 1 - errors.sum() / ((out.q - out.q.mean())**2).sum()
    return table


def paired(out):
    """A pair is two RMSEs for the same seed, pooled across all roads and p."""
    errors = out[list(ALL)].sub(out.q, axis=0).pow(2)
    assert errors.groupby(out.seed).size().eq(len(ROADS) * len(P_LIST) * 162).all()
    by_seed = np.sqrt(errors.groupby(out.seed).mean())

    entries = []
    for name in ALL[:-1]:
        difference = by_seed[name] - by_seed['D']
        wins = int((difference > 0).sum())
        losses = int((difference < 0).sum())
        # Discard exact ties. Double the smaller tail of Binomial(n, 1/2).
        n = wins + losses
        tail = sum(comb(n, i) for i in range(min(wins, losses) + 1))
        probability = min(1.0, 2 * tail / 2**n)
        entries.append([name, wins, losses, n, difference.mean(), probability])

    columns = ['model', 'D_lower', 'D_higher', 'n', 'mean_difference', 'p_exact']
    tests = pd.DataFrame(entries, columns=columns).set_index('model')
    # Holm adjustment in ascending p-value order. Assignment aligns model labels.
    raw = tests.p_exact.sort_values()
    tests['p_Holm'] = (raw * np.arange(len(raw), 0, -1)).cummax().clip(upper=1.0)
    return by_seed, tests


def report_tests(out):
    table = scores(out)
    by_seed, tests = paired(out)
    print('Table 3, independent test RMSE by seed (veh/h)')
    print(by_seed.round(5).to_string())
    print('Paired sign tests, comparing overall RMSE within each seed')
    print(tests.round(7).to_string())
    print('Overall RMSE reduction relative to each alternative (%)')
    print(((1 - table.loc['D', '全部'] / table['全部']) * 100).round(4).to_string())
    print('Independent test RMSE by CAV penetration (veh/h)')
    errors = out[list(ALL)].sub(out.q, axis=0).pow(2)
    print(np.sqrt(errors.groupby(out.p).mean()).round(5).to_string())

    # The last twelve test seeds extend the original three. Keep this
    # diagnostic separate from Table 3, which includes all fifteen.
    if len(TEST) > 3 and set(TEST[3:]).issubset(set(out.seed)):
        confirm = out[out.seed.isin(TEST[3:])]
        print('Additional twelve seeds only')
        print(scores(confirm).round(5).to_string())
        print(paired(confirm)[1].round(7).to_string())


def export_csv(folder, params, out):
    folder.mkdir(exist_ok=True, parents=True)
    by_seed, tests = paired(out)
    params.to_csv(folder / 'parameters.csv', index=False, encoding='utf-8-sig')
    out.to_csv(folder / 'predictions.csv', index=False, encoding='utf-8-sig')
    by_seed.to_csv(folder / 'rmse_by_seed.csv', encoding='utf-8-sig')
    tests.to_csv(folder / 'paired_tests.csv', encoding='utf-8-sig')


def compare(d, details=False, folder=None):
    """Run the complete Table 3 comparison, fitting before reading test errors."""
    assert len(d) == 133056 and set(d.seed) == set(TRAIN + TEST)
    train = sample(d, TRAIN)
    params = calibrate(train)

    test = sample(d, TEST)
    assert not set(train.seed) & set(test.seed) and len(test) == 106920
    out = estimate(test, params)
    if details:
        print('Calibration: u is in km/h for traditional diagrams and m/s for mixed traffic.')
        print(params.round(6).to_string(index=False))
        report_tests(out)
    if folder:
        export_csv(folder, params, out)
    return scores(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path,
                        default=ROOT / 'results' / 'simulation' / 'road_fd.csv',
                        help='CSV containing all 18 variable-demand seeds')
    parser.add_argument('--save', action='store_true',
                        help='Write fitted parameters, predictions and paired tests')
    args = parser.parse_args()

    folder = ROOT / 'reproduced' / 'comparison' / 'model' if args.save else None
    table = compare(pd.read_csv(args.data), details=True, folder=folder)
    print('Table 3. Independent test results')
    print(table.round(6).to_string())


if __name__ == '__main__':
    main()
