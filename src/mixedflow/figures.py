"""Rebuild the six figures and the two PDF supplements from the paper.

The public version of Figure 3 shows the four SUMO views. The aerial strips
used for the paper can be supplied locally. The other figures are unchanged.
"""

import shutil
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # Saving files should also work without a display.
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
import matplotlib.ticker as mt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D

from .compare import MERGES, MIXED, ROADS, mixed
from .theory import P_LIST, VF, density, flux, peak

DATA = Path(__file__).resolve().parents[2] / "data"
ROAD_LABELS = ("YTDJ", "RML", "XAM-N6", "highD 58")
F2 = "figure2_fundamental_diagrams"
F3 = "figure3_scenes"
F4 = "figure4_validation"
F5 = "figure5_rmse"
F6 = "figure6_outflow"

WIDTH = 84.18
LEFT = 11.90
AXIS_WIDTH = WIDTH - LEFT - 0.64
AXIS_HEIGHT = 23.5
SCENE_WIDTH = 83.0
INCH = 25.4
Q_LABEL = "流量 / (veh·h⁻¹)"
K_LABEL = "密度 / (veh·km⁻¹)"
V_LABEL = "速度 / (m·s⁻¹)"
P_LABEL = "CAV 渗透率"

# A given CAV penetration rate keeps its colour across Figures 2 and 4.
P_INK = {
    0.0: "#8041ad", 0.1: "#6246b5", 0.2: "#3545b2", 0.3: "#206ccb",
    0.4: "#108ed4", 0.5: "#079b9d", 0.6: "#009778", 0.7: "#86a636",
    0.8: "#eaa711", 0.9: "#ea8718", 1.0: "#d53957",
}
THEORY_P = (0.0, 0.2, 0.4, 0.6, 0.8, 1.0)
SHOW_P = (0.0, 0.6, 0.9, 1.0)
ROAD_MARKERS = ("s", "o", "^", "D")
ROAD_INK = (P_INK[0.0], P_INK[0.4], P_INK[0.9], P_INK[1.0])
ROAD_LINES = ("-", (0, (4.3, 1.6)), "-", (0, (4.3, 1.6)))

available = {font.name for font in fm.fontManager.ttflist}
chinese_fonts = ("SimSun", "STSong", "Songti SC", "Noto Serif CJK SC", "Noto Sans CJK SC", "Microsoft YaHei")
cn = next((font for font in chinese_fonts if font in available), "DejaVu Sans")
latin = next(font for font in ("Times New Roman", "Nimbus Roman", "STIXGeneral", "DejaVu Serif") if font in available)
plt.rcParams.update({
    "font.family": [latin, cn], "font.size": 7.5,
    "axes.labelsize": 7.5, "axes.labelpad": 1.55,
    "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
    "xtick.major.width": 0.6, "ytick.major.width": 0.6,
    "xtick.major.size": 2.45, "ytick.major.size": 2.45,
    "xtick.major.pad": 1.9, "ytick.major.pad": 2.25,
    "axes.linewidth": 0.7, "axes.unicode_minus": False, "axes.axisbelow": True,
    "legend.fontsize": 7.5, "axes.grid": False,
    "mathtext.fontset": "custom", "mathtext.rm": latin,
    "mathtext.it": latin + ":italic", "mathtext.bf": latin + ":bold",
    "mathtext.cal": latin, "mathtext.sf": latin, "mathtext.tt": latin,
    "pdf.fonttype": 42, "svg.fonttype": "path",
    "text.color": "#111111", "axes.edgecolor": "#0f0f0f", "axes.labelcolor": "#111111",
    "xtick.color": "#151515", "ytick.color": "#151515",
    "figure.facecolor": "white", "savefig.facecolor": "white", "axes.facecolor": "white",
    "lines.solid_capstyle": "round", "lines.dash_capstyle": "butt", "lines.scale_dashes": True,
})


def draw(samples, runs, out, shots=None):
    """Export the colour PNGs, then repeat the line plots in monochrome for print."""
    out.mkdir(exist_ok=True, parents=True)
    images = DATA / "images"
    shutil.copyfile(images / "modes.png", out / "figure1_modes.png")

    scenes = network_figure(images, shots if shots is not None else DATA / "shots")
    scenes.savefig(out / f"{F3}.svg", dpi=600)
    save(scenes, out, F3, dpi=600)

    charts = [(F2, theory, ()), (F4, comparison, (samples,)),
              (F5, improvement, (samples,)), (F6, benefits, (runs,))]
    metadata = {"Title": "图2、图4至图6（彩色及黑白线图）"}
    with PdfPages(out / "figures_2_4_5_6.pdf", metadata=metadata) as book:
        for stem, plot, args in charts:
            save(plot(*args), out, stem, book)

        thin_lines = {"axes.linewidth": 0.25, "xtick.major.width": 0.25, "ytick.major.width": 0.25}
        with plt.rc_context(thin_lines):
            for _, plot, args in charts:
                page = plot(*args, mono=True)
                book.savefig(page, dpi=600)
                plt.close(page)

    all_penetrations(samples, out, runs)


def save(fig, out, stem, book=None, dpi=900):
    fig.savefig(out / f"{stem}.png", dpi=dpi)
    if book is not None:
        book.savefig(fig, dpi=600)
    plt.close(fig)


def tick(value, _):
    """Separate thousands with a thin space in the printed labels."""
    if abs(value) < 1000:
        return f"{value:g}"
    return f"{value:,.0f}".replace(",", "\u2009")


def panel_legend(ax, handles=None, labels=None, **options):
    """Use the same compact legend in each single-column panel."""
    style = dict(
        ncol=1, loc="upper right", fontsize=7.5, frameon=False,
        fancybox=False, markerfirst=True, borderaxespad=0.46,
        borderpad=0.08, labelspacing=0.24, handlelength=1.72,
        handletextpad=0.46, columnspacing=1.00, markerscale=1.0,
    )
    style.update(options)
    if handles is None:
        return ax.legend(**style)
    return ax.legend(handles, labels, **style)


def stack(n):
    """Keep the plot area and caption margins identical on every row."""
    top, bottom = 1.70, 12.10
    row_height = top + AXIS_HEIGHT + bottom
    height = n * row_height
    fig = plt.figure(figsize=(WIDTH / INCH, height / INCH))
    axes = []
    for row in range(n):
        base = height - row_height * (1 + row)
        ax = fig.add_axes([LEFT / WIDTH, (base + bottom) / height, AXIS_WIDTH / WIDTH, AXIS_HEIGHT / height])
        ax.yaxis.set_major_formatter(mt.FuncFormatter(tick))
        ax.xaxis.set_major_formatter(mt.FuncFormatter(tick))
        ax._caption_x = (LEFT + AXIS_WIDTH / 2) / WIDTH
        ax._caption_y = (base + 0.77) / height
        axes.append(ax)
    return fig, axes


def caption(ax, i, title, xlab, ylab=Q_LABEL):
    ax.set_xlabel(xlab)
    ax.set_ylabel(ylab)
    # The supplement uses a wider, two-column layout with its own margins.
    if abs(ax.figure.get_figwidth() * INCH - WIDTH) < 0.01:
        ax.yaxis.set_label_coords((3.18 - LEFT) / AXIS_WIDTH, 0.5)
        if abs(ax.get_xbound()[1] - ax.get_xticks()[-1]) < 1e-7:
            ax.get_xticklabels()[-1].set_ha("right")
    panel = chr(97 + i)
    ax.figure.text(ax._caption_x, ax._caption_y, f"({panel})  {title}", fontsize=7.5, ha="center", va="bottom")


def line_data(p, u=VF, case="D"):
    """Walk from jam density to the speed limit, sampling more finely near it."""
    v = u * (1 - np.linspace(1.0, 0.0, 641) ** 2.35)
    k = np.array([density(float(speed), p, case) for speed in v])
    q = 3.6 * k * v
    return k, v, q


def theory(mono=False):
    """Figure 2. The same equilibrium states projected onto three pairs of axes."""
    fig, (qk, qv, kv) = stack(3)
    patterns = [
        "-", (0, (5, 2)), (0, (2.2, 1.5)), (0, (5, 1.3, 1, 1.3)),
        (0, (0.8, 1)), (0, (5, 1, 1.2, 1, 1.2, 1)),
    ]
    for i, p in enumerate(THEORY_P):
        color = "k" if mono else P_INK[p]
        k, v, q = line_data(p)
        for ax, x, y in [(qk, k, q), (qv, v, q), (kv, v, k)]:
            ax.plot(x, y, label=f"$p={p:.1f}$", color=color,
                    lw=0.75 if mono else 0.85, ls=patterns[i] if mono else "-")
            if p == 1.0:
                # At full penetration the speed limit is reached at positive
                # density. The remaining branch is free flow at constant speed.
                endpoint = 0.0 if ax is qk else v[-1]
                ax.plot([x[-1], endpoint], [y[-1], 0.0],
                        ls=(0, (3.4, 2.0)), lw=0.75, color=color, zorder=1.8)

    for ax in (qk, qv):
        ax.set_ylim(0, 4700)
        ax.set_yticks([0, 1000, 2000, 3000, 4000])
    qk.set_xlim(0, 150)
    qk.set_xticks(np.arange(0, 151, 25))
    kv.set_ylim(0, 150)
    kv.set_yticks(np.arange(0, 151, 30))
    for ax in (qv, kv):
        ax.set_xlim(0, 34.4)
        ax.set_xticks([0, 5, 10, 15, 20, 25, 30, 33.3])

    handles, labels = qk.get_legend_handles_labels()
    order = [5, 3, 1, 4, 2, 0]
    legend = panel_legend(qk, [handles[i] for i in order], [labels[i] for i in order],
                   ncol=2, columnspacing=0.76, handlelength=1.76, labelspacing=0.12, borderaxespad=0.48)
    for line in legend.get_lines():
        line.set_linewidth(0.75 if mono else 0.94)
    caption(qk, 0, "流量—密度", K_LABEL)
    caption(qv, 1, "流量—速度", V_LABEL)
    caption(kv, 2, "密度—速度", V_LABEL, K_LABEL)
    return fig


def network_figure(images, shots):
    """Use the original two-row layout only when all four local aerial strips exist."""
    with_photos = all((images / f"{road}.png").is_file() for road in ROADS)
    if not with_photos:
        print("Figure 3: SUMO views only. Third-party aerial images are not bundled.")
    left = 7.5 if with_photos else 0.25
    width = SCENE_WIDTH - left - 0.25
    photo_height = width * (0.094 * 90) / (0.454 * 170) if with_photos else 0.0
    shot_heights = [11.15, 9.15, 12.8, 5.8]
    if not with_photos:
        shot_heights = [h * width / (SCENE_WIDTH - 7.75) for h in shot_heights]
    gap = 1.35 if with_photos else 0.0
    spacing = 7.30
    blocks = [photo_height + gap + h + spacing for h in shot_heights]
    total = sum(blocks) - 2.05
    fig = plt.figure(figsize=(SCENE_WIDTH / INCH, total / INCH))
    titles = ["YTDJ  双车道汇入", "RML  单车道汇入", "XAM-N6  五车道直行", "highD 58  高速公路直行"]
    text_color = "#202a33"

    def pane(top, height, label):
        ax = fig.add_axes([left / SCENE_WIDTH, 1 - (top + height) / total,
                           width / SCENE_WIDTH, height / total])
        ax.axis("off")
        if with_photos:
            fig.text((left - 1.25) / SCENE_WIDTH, 1 - (top + height / 2) / total, label,
                     ha="right", va="center", fontsize=7.5, color=text_color)
        return ax

    for i, road in enumerate(ROADS):
        top = sum(blocks[:i]) + 0.4
        if with_photos:
            photo = pane(top, photo_height, "实景")
            # The original aerial strips use a bottom-left origin.
            image = plt.imread(images / f"{road}.png")
            photo.imshow(image[::-1], aspect="auto", interpolation="nearest")

        height = shot_heights[i]
        shot = pane(top + photo_height + gap, height, "仿真")
        image = plt.imread(shots / f"{road}.png")
        # Crop around the centreline to keep the lanes and vehicles in proportion.
        rows, columns = image.shape[:2]
        crop = height / width * columns
        shot.imshow(image, aspect="auto", interpolation="lanczos")
        shot.set_xlim(-0.5, columns - 0.5)
        shot.set_ylim(rows / 2 + crop / 2 - 0.5, rows / 2 - crop / 2 - 0.5)
        caption_y = 1 - (top + photo_height + gap + height + 2.65) / total
        fig.text((left + width / 2) / SCENE_WIDTH, caption_y, f"({chr(97 + i)})  {titles[i]}",
                 fontsize=7.5, va="center", ha="center", color=text_color)
    return fig


def ceiling(scene, p, case="D"):
    """Express the capacity of three downstream lanes per lane of the wider merge."""
    if scene not in MERGES:
        return np.inf
    lanes, speed_limit = MERGES[scene]
    return 3 * peak(float(p), case, speed_limit)[0] / lanes


def validation_curve(scene, p):
    """Return the full solid curve and the separate dashed limit in Figure 4."""
    speed_limit = 33.3 if scene == "highD58" else 16.67
    k, _, q = line_data(p, speed_limit)
    return np.r_[k, 0.0], np.r_[q, 0.0], ceiling(scene, p)


def intersections(k, q, cap):
    """Interpolate where each branch meets the downstream limit."""
    indices = np.where(np.diff(np.sign(q - cap)) != 0)[0]
    crossings = []
    for i in indices:
        x = k[i] + (k[i + 1] - k[i]) * (cap - q[i]) / (q[i + 1] - q[i])
        crossings.append(x)
    return indices, crossings


def given(samples):
    """Calculate Figures 4 and 5 at the headways specified in Section 1."""
    data = samples.copy()
    for mode in "IPD":
        raw = [flux(k, p, mode, u) for k, p, u in zip(data.k, data.p, data.obs_limit)]
        limits = [ceiling(road, p, mode) for road, p in zip(data.scene, data.p)]
        data[f"{mode}_raw"] = raw
        data[mode] = np.minimum(data[f"{mode}_raw"], limits)

    # Check the scalar calculation against the separate vectorised solver.
    # Under the same parameters Qin17 corresponds to I and Yu24 to P.
    for road, group in data.groupby("scene"):
        speed_limit = group.obs_limit.iloc[0]
        for name in MIXED:
            data.loc[group.index, f"{name}_given"] = mixed(name, group, road, speed_limit)
    for name, mode in [("Qin17", "I"), ("Yu24", "P"), ("D", "D")]:
        np.testing.assert_allclose(data[f"{name}_given"], data[mode], rtol=0, atol=2e-7)

    data["res"] = data.q - data.D
    return data


def comparison(data, mono=False):
    """Figure 4. Plot four penetration rates on each road. The supplement has all eleven."""
    fig, axes = stack(4)
    colors = [P_INK[p] for p in SHOW_P]
    styles = ["-"] * len(SHOW_P)
    if mono:
        colors = ["#303030", "#6a6a6a", "#919191", "#141414"]
        styles = ["-", (0, (4.5, 2.0)), (0, (1.3, 1.45)), (0, (4.8, 1.4, 1, 1.4))]

    for i, (road, title, ax) in enumerate(zip(ROADS, ROAD_LABELS, axes)):
        points = []
        point_colors = []
        for p, color, style in zip(SHOW_P, colors, styles):
            group = data[(data.p == p) & (data.scene == road)]
            assert len(group) == 486  # Three seeds, 162 observations each.
            points.extend(zip(group.k, group.q))
            point_colors.extend([color] * len(group))

            k, q, cap = validation_curve(road, p)
            ax.plot(k, q, c=color, lw=0.76, ls=style, zorder=3)
            if cap < q.max():
                _, crossings = intersections(k, q, cap)
                ax.plot(crossings, [cap, cap], color=color, lw=0.58, ls=(0, (4, 2)), zorder=2.5)

        # Shuffle the drawing order only. Otherwise the last series would
        # hide the others where several penetration rates share a density.
        order = np.random.default_rng(296).permutation(len(points))
        ax.scatter(*np.asarray(points)[order].T, c=np.asarray(point_colors)[order],
                   s=1.07, linewidths=0, alpha=0.48, marker="o", zorder=2)
        if i == 0:
            handles = [Line2D([], [], color=color, lw=0.77, marker="o", ms=1.75, ls=style)
                       for color, style in zip(colors, styles)]
            labels = [f"$p={p:.1f}$" for p in SHOW_P]
            order = [3, 1, 2, 0]
            panel_legend(ax, [handles[j] for j in order], [labels[j] for j in order],
                  ncol=2, columnspacing=0.92, labelspacing=0.14, borderaxespad=0.37, handlelength=1.7)
        ax.set_xlim(0, 145)
        ax.set_xticks(range(0, 141, 20))
        ax.set_ylim(0, 5200)
        ax.set_yticks([0, 1000, 2000, 3000, 4000, 5000])
        caption(ax, i, title, K_LABEL)
    return fig


def rmse_differences(data):
    """Take one RMSE per simulation first. Positive values favour D over I."""
    errors = data.assign(I2=(data.q - data.I) ** 2, D2=(data.q - data.D) ** 2)
    rmse = errors.groupby(["scene", "p", "seed"])[["I2", "D2"]].mean().pow(0.5)
    return (rmse.I2 - rmse.D2).unstack("seed")


def penetration_axis(ax):
    ax.set_xlim(-0.025, 1.031)
    ax.set_xticks(P_LIST)
    ax.xaxis.set_major_formatter(mt.FormatStrFormatter("%.1f"))


def seed_range(ax, values, means, color, mono):
    """Draw the observed min–max range across three seeds around the mean."""
    low = values.min(axis=1).to_numpy()
    high = values.max(axis=1).to_numpy()
    # In Figure 6 the means are differences of averages. For identical
    # runs, rounding can put that difference just outside the observed range.
    lengths = [np.maximum(means - low, 0.0), np.maximum(high - means, 0.0)]
    ax.errorbar(P_LIST, means, yerr=lengths, ls="none", lw=0,
                ecolor=color, elinewidth=0.34 if mono else 0.5, capsize=1.21, capthick=0.45, zorder=2)


def improvement(data, mono=False):
    """Figure 5. A negative point means accounting for degradation raised the RMSE."""
    fig, (ax,) = stack(1)
    differences = rmse_differences(data)
    for i, road in enumerate(ROADS):
        color = "k" if mono else ROAD_INK[i]
        marker = ROAD_MARKERS[i]
        values = differences.loc[road].reindex(P_LIST)
        means = values.mean(axis=1).to_numpy()
        seed_range(ax, values, means, color, mono)
        ax.plot(P_LIST, means, color=color, label=ROAD_LABELS[i], ls=ROAD_LINES[i], lw=0.79,
                marker=marker, ms=3.23 if marker == "^" else 2.69, mew=0.64,
                mfc="white" if i % 2 == 0 else color, zorder=3)

    penetration_axis(ax)
    ax.axhline(0.0, lw=0.53, color="#626262", ls=(0, (5, 2.4)), zorder=1.5)
    ax.set_ylim(-250, 300)
    ax.set_yticks([-200, -100, 0, 100, 200, 300])
    handles, labels = ax.get_legend_handles_labels()
    panel_legend(ax, handles, labels, loc="upper left", ncol=2, columnspacing=0.92,
          labelspacing=0.17, borderaxespad=0.36, handlelength=1.68)
    ax.set_ylabel("RMSE 差值 / (veh·h⁻¹)")
    ax.yaxis.set_label_coords((3.18 - LEFT) / AXIS_WIDTH, 0.5)
    ax.set_xlabel(P_LABEL)
    fig.set_size_inches(WIDTH / INCH, 34.05 / INCH)
    ax.set_position([LEFT / WIDTH, 8.85 / 34.05, AXIS_WIDTH / WIDTH, AXIS_HEIGHT / 34.05])
    return fig


def table4(runs):
    """Use exit counts over the 180 s measurement window for Table 4 and Figure 6."""
    fixed = runs[runs.demand == 5000]
    assert np.allclose(fixed.q_out, 3600 * fixed.exited / (180 * fixed.exit_lanes))
    assert len(fixed) == 396 and fixed.groupby(["scene", "mode", "p"]).size().eq(3).all()

    means = fixed.pivot_table(index=["scene", "p"], values="q_out", columns="mode")
    means["gain"] = means.P - means.D
    # Only a positive initial loss defines a percentage. Keep negative gains.
    loss = means.I - means.D
    means["eta_s"] = 100 * means.gain / loss.where(loss > 0)
    return means


def road_effect(ax, runs, kind, mono=False, leg=False):
    means = table4(runs)
    for i, road in enumerate(ROADS):
        color = "k" if mono else ROAD_INK[i]
        marker = ROAD_MARKERS[i]
        values = means.loc[road].reindex(P_LIST)[kind].to_numpy()
        if kind == "gain":
            fixed = runs[(runs.demand == 5000) & (runs.scene == road)]
            trials = fixed.pivot(index=["p", "seed"], values="q_out", columns="mode")
            changes = (trials.P - trials.D).unstack().reindex(P_LIST)
            seed_range(ax, changes, values, color, mono)
        ax.plot(P_LIST, values, color=color, label=ROAD_LABELS[i], ls=ROAD_LINES[i], lw=0.84,
                marker=marker, ms=3.26 if marker == "^" else 2.77, mew=0.65,
                mfc="white" if i % 2 == 0 else color, zorder=3)

    penetration_axis(ax)
    reference = 50.0 if kind == "eta_s" else 0.0
    ax.axhline(reference, lw=0.56, color="#535353", ls=(0, (5, 2.4)), zorder=1.5)
    if kind == "eta_s":
        ax.set_ylim(-56, 111)
        ax.set_yticks([-50, 0, 50, 100])
    if kind == "gain":
        ax.set_ylim(-550, 1330)
        ax.set_yticks([-500, 0, 500, 1000])
    if leg:
        panel_legend(ax, loc="upper left", ncol=2, columnspacing=1.03, labelspacing=0.18,
              borderaxespad=0.42, handlelength=1.75)


def benefits(runs, mono=False):
    """Figure 6. Keep absolute outflow changes and recovery percentages on separate axes."""
    fig, (gain, recovery) = stack(2)
    road_effect(gain, runs, "gain", mono, leg=True)
    caption(gain, 0, "单车道流量变化量", P_LABEL, r"$(S_1-S)$ / (veh·h⁻¹)")
    road_effect(recovery, runs, "eta_s", mono)
    caption(recovery, 1, "改善通信所弥补的流量差比例", P_LABEL, r"$\eta_s$ / %")
    return fig


def series(ax, data, scene, p, ymax=3000, notes=False, mono=False):
    """One panel of the supplement, with every 10 s interval for this road and rate."""
    group = data[(data.scene == scene) & (data.p == p)]
    k, q, cap = validation_curve(scene, p)
    color = "#444444" if mono else "#d12422"
    ax.scatter(group.k, group.q, marker="o", linewidths=0, s=1.68, alpha=0.57 if mono else 0.66,
               c=color, label="仿真数据", zorder=3, clip_on=True)
    curve, = ax.plot(k, q, color="k" if mono else "#151515",
                     lw=0.75 if mono else 0.84, zorder=2, label="解析基本图")
    handles = [curve]
    labels = ["解析基本图"]
    if cap < q.max():
        _, crossings = intersections(k, q, cap)
        assert len(crossings) == 2
        dashed, = ax.plot(crossings, [cap, cap], color="k" if mono else "#154573",
                          ls=(0, (5.0, 2.35)), lw=0.75 if mono else 0.86, zorder=2.35)
        handles.append(dashed)
        labels.append("下游通行能力折算值")

    handles.append(Line2D([], [], ls="", marker="o", c=color, ms=2.6))
    labels.append("仿真数据")
    ax.set_xlim(0, 145)
    ax.set_xticks(range(0, 141, 20))
    ax.set_ylim(0, ymax)
    step = 1000 if ymax > 4000 else (800 if ymax >= 3400 else 600)
    ax.set_yticks(np.arange(0, ymax + 1, step))
    if notes:
        panel_legend(ax, handles, labels, handlelength=1.85, borderaxespad=0.43, labelspacing=0.21)
    return group


def residual_panel(ax, data, scene):
    """The twelfth panel shows signed residuals, so the direction of bias stays visible."""
    residuals = data[data.scene == scene].groupby(["p", "seed"]).res.mean().unstack()
    means = residuals.mean(axis=1).to_numpy()
    lengths = [means - residuals.min(axis=1).to_numpy(), residuals.max(axis=1).to_numpy() - means]
    ax.errorbar(residuals.index, means, yerr=lengths,
                lw=0.76, ms=2.9, marker="o", capsize=1.6, color="#225a9b")
    ax.axhline(0, color=".3", ls="--", lw=0.61)
    ax.set_ylim(-250, 300)
    ax.set_xlim(-0.03, 1.03)
    ax.set_xticks(P_LIST)
    ax.xaxis.set_major_formatter(mt.FormatStrFormatter("%.1f"))


def impacts(runs, mono=False):
    """Last page of the supplement. Compare the three outflows before taking differences."""
    fixed = runs[runs.demand == 5000]
    fig, axes = stack(4)
    styles = [
        ("I", "忽略功能退化", P_INK[0.0], "s", (0, (5.5, 2.0))),
        ("P", "相邻 CAV 通信可靠", P_INK[0.6], "^", (0, (3.5, 1.5, 1.0, 1.5))),
        ("D", "本文模型", P_INK[1.0], "o", "-"),
    ]
    for i, (ax, road, title) in enumerate(zip(axes, ROADS, ROAD_LABELS)):
        ax.set_ylim(1000, 5250)
        ax.set_yticks([1000, 2000, 3000, 4000, 5000])
        penetration_axis(ax)
        for mode, label, color, marker, line in styles:
            if mono:
                color = "k"
            group = fixed[(fixed.scene == road) & (fixed["mode"] == mode)]
            values = group.groupby("p").q_out.agg(["min", "max", "mean"])
            x = values.index.to_numpy()
            q = values["mean"].to_numpy()
            lengths = [q - values["min"].to_numpy(), values["max"].to_numpy() - q]
            ax.errorbar(x, q, yerr=lengths, lw=0, ecolor=color, elinewidth=0.25 if mono else 0.50,
                        capsize=1.35, capthick=0.25 if mono else 0.48, zorder=1.7, ls="none")
            ax.plot(x, q, label=label, marker=marker, color=color, ls=line, lw=0.75 if mono else 0.83,
                    markeredgewidth=0.65, ms=3.10 if marker == "^" else 2.67,
                    markerfacecolor=color if mode == "D" else "white", clip_on=False)
        if i == 0:
            panel_legend(ax, loc="upper left", handlelength=1.9, handletextpad=0.46,
                  borderaxespad=0.50, labelspacing=0.21)
        caption(ax, i, title, P_LABEL)
    return fig


def all_penetrations(data, out, roads):
    """One page per road at all eleven CAV shares, then a page of fixed-demand runs."""
    metadata = {"Title": "四个路段在11种CAV渗透率下的流量—密度关系"}
    with PdfPages(out / "all_penetration_rates.pdf", metadata=metadata) as pdf:
        for scene, label in zip(ROADS, ROAD_LABELS):
            width, height = 184.0, 292.0
            fig = plt.figure(figsize=(width / INCH, height / INCH))
            ymax = 5250 if scene == "highD58" else 4000
            for i in range(12):
                left = 14.1 + (i % 2) * 91.5
                bottom = height - 44.8 - 46.5 * (i // 2)
                ax = fig.add_axes([left / width, bottom / height, 73.4 / width, 32.8 / height])
                ax.xaxis.set_major_formatter(mt.FuncFormatter(tick))
                ax.yaxis.set_major_formatter(mt.FuncFormatter(tick))
                ax._caption_x = (left + 36.7) / width
                ax._caption_y = (bottom - 11.8) / height
                if i < len(P_LIST):
                    p = P_LIST[i]
                    group = series(ax, data, scene, p, ymax, notes=(i == 0))
                    assert len(group) == 486
                    caption(ax, i, f"$p={p:.1f}$", K_LABEL)
                else:
                    residual_panel(ax, data, scene)
                    caption(ax, i, "3次仿真的均值和范围", P_LABEL, "平均残差 / (veh·h⁻¹)")
            fig.text(0.5, 0.985, label + "    不同 CAV 渗透率下的流量—密度关系",
                     fontsize=10, ha="center", va="center")
            pdf.savefig(fig, dpi=600)
            plt.close(fig)

        outflows = impacts(roads)
        pdf.savefig(outflows, dpi=600)
        plt.close(outflows)
