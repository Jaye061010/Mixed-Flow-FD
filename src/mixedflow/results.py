"""Build the paper from SUMO records. See compute() for the order of operations."""

from pathlib import Path

import numpy as np
import pandas as pd

from . import compare, figures, theory

ROOT = Path(__file__).resolve().parents[2]
TABLES = ("table1_modes", "table2_capacity", "table3_comparison", "table4_outflow")
RUN_KEY = ["scene", "seed", "demand", "p", "mode"]
# Match the Chinese paper headings so readers can check a cell against the PDF.
MODEL_NAMES = {
    "Qin17": "秦严严等[4]",
    "QW19": "Qin和Wang[25]",
    "Jiang23": "Jiang等[26]",
    "Yu24": "Yu等[27]",
    "D": "本文模型",
}


def compute(data, out, shots=None):
    """Reproduce all tables and figures, then compare tables at the published precision."""
    if figures.cn == "DejaVu Sans":
        raise RuntimeError("The figures use Chinese labels. Install SimSun, Microsoft YaHei or Noto Sans CJK SC.")

    print("1/4  Check the demand sweep and fixed-demand runs", flush=True)
    train, test = read_sweep(data)
    runs, diagnostics = read_fixed_demand(data)

    print("2/4  Fit eight models on three seeds and evaluate them on the other fifteen", flush=True)
    parameters = compare.calibrate(train)
    predictions = compare.estimate(test, parameters)
    scores = compare.scores(predictions)
    compare.export_csv(out / "model", parameters, predictions)
    theory.export_csv(out / "model" / "capacity.csv")

    print("3/4  Write Tables 1–4 and the data behind each plot", flush=True)
    flows = figures.table4(runs)
    paper_tables = tables(scores, flows)
    for name, frame in zip(TABLES, paper_tables):
        save(frame, out / "tables", name)

    # Figures 4 and 5 use the paper's prescribed headways. Only Table 3 uses
    # the fitted parameters and the held-out runs above.
    samples = figures.given(train)
    trials = plot_data(samples, runs[runs.demand == 5000], flows, out / "plot_data")

    print("4/4  Draw the paper figures and the supplement", flush=True)
    figures.draw(samples, runs, out / "figures", shots)

    # Reading the published tables last keeps their values out of the fit.
    passed, lines = check_tables(paper_tables, ROOT / "results" / "tables")
    lines.append("")
    lines.extend(highlights(samples, predictions, scores, trials, diagnostics))
    message = "\n".join(lines) + "\n"
    (out / "verification.txt").write_text(message, encoding="utf-8-sig")
    print("\n" + message)
    return passed


def read_sweep(data):
    sweep = pd.read_csv(data / "road_fd.csv")
    # sample() checks each run before discarding its first six 10 s intervals.
    train = compare.sample(sweep, compare.TRAIN)
    test = compare.sample(sweep, compare.TEST)
    if (len(sweep), len(train), len(test)) != (133056, 21384, 106920):
        raise ValueError("Expected all 18 seeds of the demand sweep in road_fd.csv.")
    return train, test


def read_fixed_demand(data):
    runs = pd.read_csv(data / "runs.csv")
    windows = pd.read_csv(data / "windows.csv")
    diagnostics = pd.read_csv(data / "diagnostics.csv")
    if (len(runs), len(windows), len(diagnostics)) != (612, 4896, 28):
        raise ValueError("Incomplete fixed-demand records. Check runs.csv, windows.csv and diagnostics.csv.")
    if runs.duplicated(RUN_KEY).any() or windows.duplicated(RUN_KEY + ["start_s"]).any():
        raise ValueError("A fixed-demand run or window appears more than once.")

    # Every run contains eight 30 s windows. The reported exit count covers
    # the last six. Match the run keys too, since two runs can have equal counts.
    counts = windows[windows.start_s >= 60].groupby(RUN_KEY).exited.sum()
    reported = runs.set_index(RUN_KEY).exited.sort_index()
    pd.testing.assert_series_equal(counts, reported, check_dtype=False)
    return runs, diagnostics


def save(frame, directory, name):
    directory.mkdir(exist_ok=True, parents=True)
    frame.to_csv(directory / f"{name}.csv", index=False, encoding="utf-8-sig")


def tables(scores, flows):
    # Table 1 gives model definitions. Each row lists the follower first.
    modes = pd.DataFrame(
        [
            ["CAV", "CAV", "可用",   "CACC", "p²r"],
            ["CAV", "CAV", "不可用", "ACC",  "p²(1−r)"],
            ["CAV", "HDV", "无",     "ACC",  "p(1−p)"],
            ["HDV", "CAV", "—",      "IDM",  "(1−p)p"],
            ["HDV", "HDV", "—",      "IDM",  "(1−p)²"],
        ],
        columns=["后车", "前车", "协同信息", "跟驰模式", "发生概率"],
    )

    # Table 2 uses the higher speed limit. The full capacity.csv also has
    # the lower limit and reports recovery as a fraction instead of a percentage.
    capacity = pd.DataFrame([theory.split(p) for p in theory.P_LIST])
    capacity = capacity[["p", "Q_I", "Q_P", "Q_D", "k_D", "v_D", "recovery", "recovery_bound"]].copy()
    capacity[["recovery", "recovery_bound"]] *= 100
    capacity.columns = [
        "p", "Q0_veh_h", "Q1_veh_h", "Q_veh_h", "k_star_veh_km", "v_star_m_s",
        "恢复比例_pct", "恢复比例上界_pct",
    ]

    comparison = scores.rename(index=MODEL_NAMES).rename_axis("模型").reset_index()

    # Table 4 puts the three controls side by side for each road.
    outflow = pd.DataFrame({"p": theory.P_LIST})
    for road in compare.ROADS:
        for mode, symbol in [("I", "S0"), ("P", "S1"), ("D", "S")]:
            outflow[f"{road}_{symbol}"] = flows.loc[road, mode].reindex(theory.P_LIST).to_numpy()
    return modes, capacity, comparison, outflow


def export_curves(out):
    rows = []
    for p in figures.THEORY_P:
        k, v, q = figures.line_data(p)
        rows.extend((p, x, y, z) for x, y, z in zip(k, v, q))
        if p == 1:
            # All-CAV traffic can still travel at v_f below the critical density.
            rows.append((p, 0.0, v[-1], 0.0))
    save(pd.DataFrame(rows, columns=["p", "k", "v", "q"]), out, "figure2_curves")

    rows = []
    for road in compare.ROADS:
        for p in theory.P_LIST:
            k, q, cap = figures.validation_curve(road, p)
            # Add the two endpoints to the CSV so a reader can reconstruct
            # the dashed segment even when the curve samples miss both crossings.
            if cap < q.max():
                indices, crossings = figures.intersections(k, q, cap)
                k = np.insert(k, indices + 1, crossings)
                q = np.insert(q, indices + 1, cap)
            shown = int(p in figures.SHOW_P)
            for density, flow in zip(k, q):
                dashed = cap if flow >= cap else None
                rows.append((road, p, shown, density, flow, dashed))
    curves = pd.DataFrame(rows, columns=["scene", "p", "in_fig4", "k", "q", "dashed_q"])
    save(curves, out, "figure4_curves")


def plot_data(samples, fixed, flows, out):
    export_curves(out)
    points = samples[["scene", "p", "seed", "start_s", "k", "v", "q", "I", "P", "D", "res"]].copy()
    points.insert(2, "in_fig4", points.p.isin(figures.SHOW_P).astype(int))
    save(points, out, "figure4_observations")

    order = pd.MultiIndex.from_product([compare.ROADS, theory.P_LIST], names=["scene", "p"])
    differences = figures.rmse_differences(samples).reindex(order)
    errors = differences.add_prefix("delta_").copy()
    errors["mean"] = differences.mean(axis=1)
    errors["min"] = differences.min(axis=1)
    errors["max"] = differences.max(axis=1)
    save(errors.reset_index(), out, "figure5_rmse")

    # Pair the two controls within a seed before taking the range of changes.
    trials = fixed.pivot(index=["scene", "p", "seed"], columns="mode", values="q_out")
    gain = (trials.P - trials.D).unstack("seed")
    outflow = flows.reindex(order).copy()
    outflow["min"] = gain.min(axis=1)
    outflow["max"] = gain.max(axis=1)
    outflow = outflow.rename(columns={"I": "S0", "P": "S1", "D": "S", "eta_s": "eta_s_pct"})
    save(outflow.reset_index(), out, "figure6_outflow")
    return trials


def check_tables(generated, ref):
    """Keep matching undefined values (e.g. recovery at p=0) out of the mismatch count."""
    passed = True
    lines = []
    for name, frame in zip(TABLES, generated):
        path = ref / f"{name}.csv"
        if not path.is_file():
            passed = False
            lines.append(f"{name}: missing reference CSV")
            continue

        paper = pd.read_csv(path, encoding="utf-8-sig")
        if not paper.columns.equals(frame.columns) or paper.shape != frame.shape:
            raise ValueError(f"Column names or table dimensions changed for {name}.")

        mismatches = []
        for column in paper:
            expected = paper[column]
            actual = frame[column]
            if pd.api.types.is_numeric_dtype(expected):
                precision = {"Q0_veh_h": 2, "Q1_veh_h": 2, "Q_veh_h": 2, "R²": 3}.get(column, 1)
                expected = expected.round(precision)
                actual = actual.round(precision)
            same = (expected == actual) | (expected.isna() & actual.isna())
            for row in np.flatnonzero(~same):
                mismatches.append(f"{column}, row {row + 1}")

        if mismatches:
            passed = False
            lines.append(f"{name}: {len(mismatches)} differences, first at {mismatches[0]}")
        else:
            lines.append(f"{name}: matches the paper")
    return passed, lines


def highlights(samples, predictions, scores, trials, diagnostics):
    """Recreate the checks quoted in the text, including the YTDJ exception."""
    recovery_60 = 100 * theory.split(0.6)["recovery"]
    recovery_90 = 100 * theory.split(0.9)["recovery"]
    rmse_i = np.sqrt(np.mean((samples.q - samples.I) ** 2))
    rmse_d = np.sqrt(np.mean((samples.q - samples.D) ** 2))

    # Here we count individual road/seed pairs. Figure 6 instead shows a
    # ratio of mean outflows on each road. Both leave nonpositive losses blank.
    loss = trials.I - trials.D
    recovery = 100 * (trials.P - trials.D) / loss.where(loss > 0)
    pairs = recovery.unstack("p")
    crossed = ((pairs[0.8] < 50) & (pairs[0.9] > 50)).sum()

    # At p=1, I and P share a simulation. Only I is present in diagnostics.
    pure = diagnostics[(diagnostics.scene == "YTDJ") & (diagnostics.p == 1) & (diagnostics.demand == 5000)]
    by_route = pure.groupby("mode")[["route0_exited_180s", "route1_exited_180s"]].sum()
    main, ramp = by_route.loc["I"] - by_route.loc["D"]
    return [
        f"Calibration: {len(samples):,} intervals. Independent test: {len(predictions):,} intervals.",
        f"Table 2. Capacity recovery at p=0.6 and 0.9: {recovery_60:.1f}% and {recovery_90:.1f}%.",
        f"Figure 5. RMSE with the prescribed parameters (I vs D): {rmse_i:.1f} vs {rmse_d:.1f} veh/h.",
        f"Table 3. Model D on the test seeds: RMSE {scores.loc['D', '全部']:.1f} veh/h, "
        f"R² {scores.loc['D', 'R²']:.3f}.",
        f"Figure 6. Recovery rose from below 50% at p=0.8 to above 50% at p=0.9 "
        f"for {crossed}/{len(pairs)} road/seed pairs.",
        f"Table 4. YTDJ, all CAVs. P minus D over three seeds: {main:+.0f} vehicles on the mainline, "
        f"{ramp:+.0f} on the ramp.",
    ]
