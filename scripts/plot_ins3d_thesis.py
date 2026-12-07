#!/usr/bin/env python3
"""The 3-D INS figures of the thesis chapters (method 07_01 and results 08_03), from the
Monte Carlo summaries of monte_carlo_ins_3d.py and the seed-42 run of the calibrated case.

usage: plot_ins3d_thesis.py [--out DIR]

Written to out/3D/ (results chapter) and out/3d_dive/ (method chapter), under the names the
chapters include:

    3D/poor_drift_filters_and_smoothers.pdf        position RMSE against the distance travelled
    3D/calibrated_drift_filters_and_smoothers.pdf  without GNSS, filters and smoothers
    3D/poor_mean_error_along_path_3d.pdf           position RMSE along the path, all six
    3D/benign_mean_error_along_path_3d.pdf         the same, calibrated and realistic dive
    3D/poor_yaw_vs_reported.pdf                    yaw RMSE against the reported yaw std.
    3D/poor_attitude_start.pdf                     attitude RMSE in the first 60 s
    3D/calibrated_runs_all_six.pdf                 position RMSE of every run
    3D/realistic_runs_all_six.pdf
    3D/calibrated_path_zoom.pdf                    seed 42 from above, with a zoom
    3D/smoothing_gain_per_run.pdf                  smoother against filter, run by run
    3d_dive/poor_peak_from_yaw.pdf                 position RMSE against yaw RMSE x distance
    3d_dive/poor_overconfidence_all_six.pdf        actual over reported position error
    3d_dive/calibrated_single_run_position_filters.pdf    seed 42, error with the 95% band
    3d_dive/calibrated_single_run_position_smoothers.pdf
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patheffects
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from mpl_toolkits.mplot3d.art3d import Line3DCollection

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plot_ins3d_method_comparison import (COLORS, DASHED, DENIED, FONT, LEGEND, MUTED,  # noqa: E402
                                          TRUTH, WIDTH, style_time, time_axis)
from plot_ins3d_monte_carlo import load, thin  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CASES = {"poor": "exaggerated_poor_initialization", "calibrated": "post_initialization",
         "realistic": "realistic_long_dive"}
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
PAIRS = tuple(zip(FILTERS, SMOOTHERS))
FILES = {"EKF": ("ekf_filter", "updated"), "ERTS": ("ekf_smoother", "smoothed"),
         "UKF": ("ukf_filter", "updated"), "URTSS": ("ukf_smoother", "smoothed"),
         "IEKF": ("ieks_filter", "updated"), "IEKS": ("ieks_smoother", "smoothed")}
ERROR_MAP = LinearSegmentedColormap.from_list(
    "error", ["#DDD6CB", "#E9B76A", "#D9733F", "#A8352F", "#5A1414"])


def case_dir(case):
    return ROOT / "results/INS3D" / CASES[case] / "comparison/figure_eight"


def truth_position(case):
    data = pd.read_csv(case_dir(case) / "data/truth.csv", usecols=["x_true_0", "x_true_1", "x_true_2"])
    return data.to_numpy()


def outage(summary):
    t = time_axis(summary)
    start, end = summary["denied"]
    return t, (t >= start) & (t < end)


def travelled(position, mask):
    """Distance along the path since the first step of the mask, zero before it."""
    step = np.r_[0.0, np.linalg.norm(np.diff(position, axis=0), axis=1)]
    first = np.argmax(mask)
    distance = np.cumsum(step)
    return np.clip(distance - distance[first], 0.0, None)


def tidy(axis):
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)


def panel_title(axis, text, pad=4):
    axis.set_title(text, loc="left", fontweight="bold", pad=pad)


def save(figure, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path)
    plt.close(figure)
    print(path)


# --- drift against the distance travelled ------------------------------------------------------

def drift_figure(summary, position, percents):
    t, mask = outage(summary)
    distance = travelled(position, mask)
    total = distance[mask][-1]
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.8), sharey=True, layout="constrained")
    top = max(summary[n]["rmse_t"][mask].max() for n in FILTERS + SMOOTHERS) * 1.1

    axis = axes[0]
    for p in percents:
        axis.plot([0, total], [0, total * p / 100], color=MUTED, linewidth=0.7,
                  linestyle=(0, (1, 1.5)), zorder=1)
        x = min(total, top / 1.05 / (p / 100))
        axis.text(x, x * p / 100, f"{p:g} %", color=MUTED, fontsize=FONT - 1.5,
                  ha="right", va="bottom")
    for n in FILTERS:
        d, v = thin(distance[mask], summary[n]["rmse_t"][mask], squared=True)
        axis.plot(d, v, color=COLORS[n], linewidth=1.5, zorder=2)
    ends = sorted(((summary[n]["rmse_t"][mask][-1], n) for n in FILTERS), reverse=True)
    label_y = spread_labels([e for e, _ in ends], top * 0.07)
    for (end, n), y in zip(ends, label_y):
        axis.text(total * 1.04, y, f"{n}  {percent(100 * end / total)} %", color=COLORS[n],
                  fontweight="bold", va="center", fontsize=FONT - 0.5)
    axis.set_xlim(0, total * 1.3)
    panel_title(axis, "Filters")

    axis = axes[1]
    lines = []
    for n in SMOOTHERS:
        v = summary[n]["rmse_t"][mask]
        d, vt = thin(distance[mask], v, squared=True)
        axis.plot(d, vt, color=COLORS[n], linewidth=1.5, zorder=2)
        k = np.argmax(v)
        axis.plot(distance[mask][k], v[k], "o", color=COLORS[n], markersize=4, zorder=3)
        axis.plot([distance[mask][k]] * 2, [0, v[k]], color=COLORS[n], linewidth=0.8,
                  linestyle=(0, (1, 1.5)), zorder=1)
        lines.append((n, v[k], distance[mask][k]))
    for i, (n, peak, where) in enumerate(lines):
        axis.text(0.97, 0.95 - 0.1 * i, f"{n}  max {peak:.3g} m after {where:.0f} m",
                  color=COLORS[n], fontweight="bold", ha="right", va="top",
                  fontsize=FONT - 0.5, transform=axis.transAxes)
    axis.set_xlim(0, total)
    panel_title(axis, "Smoothers")

    for axis in axes:
        tidy(axis)
        axis.set_xlabel("distance travelled without GNSS [m]")
        axis.set_ylim(0, top)
    axes[0].set_ylabel("position RMSE [m]")
    return figure


def percent(value):
    return f"{value:.1f}" if value >= 1 else f"{value:.2f}"


def spread_labels(values, gap):
    """Label heights near the values, at least gap apart, in the given (descending) order."""
    out = []
    for v in values:
        out.append(min(v, out[-1] - gap) if out else v)
    return out


# --- error along the path in 3-D ---------------------------------------------------------------

def path_panel(axis, position, error, mask, norm, every, zoom=1.0):
    """The path, the outage coloured by the error and the rest thin and grey."""
    p = position[::every]
    e = error[::every]
    m = mask[::every]
    xyz = np.c_[p[:, 1], p[:, 0], p[:, 2]]  # east, north, down
    segments = np.stack([xyz[:-1], xyz[1:]], axis=1)
    inside = m[:-1] & m[1:]
    axis.add_collection3d(Line3DCollection(segments[~inside], colors="#C9C4BA", linewidths=0.6))
    axis.add_collection3d(Line3DCollection(segments[inside], cmap=ERROR_MAP, norm=norm,
                                           array=0.5 * (e[:-1] + e[1:])[inside], linewidths=2.2))
    first, last = np.argmax(mask), len(mask) - 1 - np.argmax(mask[::-1])
    axis.scatter(*np.r_[position[first, 1], position[first, 0], position[first, 2]], s=22,
                 facecolors="white", edgecolors=TRUTH, linewidths=0.9, depthshade=False, zorder=5)
    axis.scatter(*np.r_[position[last, 1], position[last, 0], position[last, 2]], s=18,
                 marker="^", color=TRUTH, depthshade=False, zorder=5)
    k = np.flatnonzero(mask)[np.argmax(error[mask])]
    axis.scatter(position[k, 1], position[k, 0], position[k, 2], s=30, color="#3A3A3A",
                 edgecolors="white", linewidths=0.6, depthshade=False, zorder=6)
    axis.set_xlim(position[:, 1].min() - 2, position[:, 1].max() + 2)
    axis.set_ylim(position[:, 0].min() - 2, position[:, 0].max() + 2)
    axis.set_zlim(position[:, 2].max() + 1, min(position[:, 2].min() - 1, 0))
    axis.set_xticks([-40, 0, 40])
    axis.set_yticks([-40, 0, 40])
    axis.set_zticks([0, 4, 8, 12, 16])
    axis.tick_params(labelsize=FONT - 2, pad=0)
    axis.set_xlabel("east [m]", fontsize=FONT - 1, labelpad=-4)
    axis.set_ylabel("north [m]", fontsize=FONT - 1, labelpad=-4)
    axis.set_zlabel("")
    axis.view_init(elev=24, azim=-60)
    axis.set_box_aspect((1, 1, 0.6), zoom=zoom)
    for pane in (axis.xaxis.pane, axis.yaxis.pane, axis.zaxis.pane):
        pane.set_facecolor("#F7F5F1")
        pane.set_edgecolor("#DDD8CF")
    return k


def peak_text(summary, position, error, mask, k):
    t = time_axis(summary)
    distance = travelled(position, mask)
    return f"max {error[k]:.3g} m, {percent(100 * error[k] / distance[k])} % at {t[k]:.0f} s"


def poor_path_figure(summary, position):
    _, mask = outage(summary)
    every = max(1, int(round(0.25 / summary["dt"])))
    norm = Normalize(0, max(summary[n]["rmse_t"][mask].max() for n in FILTERS + SMOOTHERS))
    figure = plt.figure(figsize=(WIDTH, 5.6))
    for row, (title, names) in enumerate((("Filters", FILTERS), ("Smoothers", SMOOTHERS))):
        bottom = (0.55, 0.11)[row]
        figure.text(0.01, bottom + 0.425, title, fontweight="bold", fontsize=FONT + 0.5)
        for col, n in enumerate(names):
            left = col * 0.315
            axis = figure.add_axes([left, bottom, 0.32, 0.33], projection="3d")
            error = summary[n]["rmse_t"]
            k = path_panel(axis, position, error, mask, norm, every, zoom=0.92)
            figure.text(left + 0.03, bottom + 0.375, n, color=COLORS[n], fontweight="bold",
                        fontsize=FONT + 0.5)
            figure.text(left + 0.03, bottom + 0.345, peak_text(summary, position, error, mask, k),
                        fontsize=FONT - 1.5)
            if col == 2:
                axis.set_zlabel("depth [m]", fontsize=FONT - 1, labelpad=-6)
    bar = figure.add_axes([0.3, 0.06, 0.4, 0.018])
    colorbar = figure.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=ERROR_MAP), cax=bar,
                               orientation="horizontal")
    colorbar.set_label(f"position RMSE over the {summary['runs']} runs [m]", fontsize=FONT - 1)
    colorbar.ax.tick_params(labelsize=FONT - 1.5)
    return figure


def benign_path_figure(summaries, positions):
    figure = plt.figure(figsize=(WIDTH, 6.0))
    titles = ("Calibrated", "Realistic 30 min dive")
    for row, (summary, position, title) in enumerate(zip(summaries, positions, titles)):
        _, mask = outage(summary)
        every = max(1, int(round(0.5 / summary["dt"])))
        norm = Normalize(0, max(summary[n]["rmse_t"][mask].max() for n in ("EKF", "ERTS")))
        bottom = (0.53, 0.04)[row]
        for col, (n, label) in enumerate((("EKF", "EKF, UKF, IEKF"), ("ERTS", "ERTS, URTSS, IEKS"))):
            left = 0.0 + col * 0.43
            axis = figure.add_axes([left, bottom, 0.45, 0.36], projection="3d")
            error = summary[n]["rmse_t"]
            k = path_panel(axis, position, error, mask, norm, every, zoom=1.05)
            figure.text(left + 0.04, bottom + 0.385, label, color=COLORS[("UKF", "URTSS")[col]],
                        fontweight="bold", fontsize=FONT)
            figure.text(left + 0.04, bottom + 0.355, peak_text(summary, position, error, mask, k),
                        fontsize=FONT - 1.5)
            if col == 1:
                axis.set_zlabel("depth [m]", fontsize=FONT - 1, labelpad=-6)
        bar = figure.add_axes([0.9, bottom + 0.04, 0.016, 0.3])
        colorbar = figure.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=ERROR_MAP), cax=bar)
        colorbar.set_label(f"position RMSE over the {summary['runs']} runs [m]",
                           fontsize=FONT - 1.5)
        colorbar.ax.tick_params(labelsize=FONT - 1.5)
        figure.text(0.01, bottom + 0.425, title, fontweight="bold", fontsize=FONT + 0.5)
    return figure


# --- yaw and attitude --------------------------------------------------------------------------

def yaw_figure(summary):
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH + 0.2, 6.0), sharex=True, sharey=True,
                                layout="constrained")
    curves = []
    for row, (f, s) in enumerate(PAIRS):
        for col, n in enumerate((f, s)):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            tt, v = thin(t, summary[n]["yaw_rmse_t"], squared=True)
            _, sd = thin(t, np.degrees(summary[n]["component_sigma_t"][:, 8]), squared=True)
            axis.plot(tt, v, color=COLORS[n], linewidth=1.1)
            axis.plot(tt, sd, color=COLORS[n], linewidth=1.0, linestyle=DASHED)
            curves += [v, sd]
            axis.set_title(n, loc="left", fontsize=FONT, pad=3 if row else 12)
            if row == 2:
                axis.set_xlabel("time [s]")
        axes[row, 0].set_ylabel("yaw [deg]")
    axis = axes[0, 0]
    axis.set_yscale("log")
    low = max(0.3, np.nanmin(np.concatenate(curves)) * 0.8)
    axis.set_ylim(low, np.nanmax(np.concatenate(curves)) * 1.3)
    ticks = [v for v in (0.5, 1, 2, 5, 10, 20, 50, 100) if low <= v]
    axis.yaxis.set_major_locator(matplotlib.ticker.FixedLocator(ticks))
    axis.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g"))
    axis.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.0, label="yaw RMSE over the runs"),
                           Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED,
                                  label="reported yaw standard deviation")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


def attitude_start_figure(summary, seconds=60.0):
    t = time_axis(summary)
    window = t <= seconds
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.6), sharey=True, layout="constrained")
    values = []
    for axis, (title, names) in zip(axes, (("Filters", FILTERS), ("Smoothers", SMOOTHERS))):
        axis.axvspan(summary["denied"][0], seconds, color=DENIED, linewidth=0, zorder=0)
        ends = []
        for n in names:
            v = summary[n]["attitude_rmse_t"][window]
            tt, vt = thin(t[window], v, squared=True)
            axis.plot(tt, vt, color=COLORS[n], linewidth=1.5)
            values.append(vt)
            ends.append((vt[-1], n))
        ends.sort(reverse=True)
        heights = np.exp(spread_labels([np.log(e) for e, _ in ends], 0.24))
        for (_, n), y in zip(ends, heights):
            axis.text(seconds * 1.02, y, n, color=COLORS[n], fontweight="bold", va="center",
                      fontsize=FONT - 0.5)
        tidy(axis)
        axis.set_xlim(0, seconds)
        axis.set_xlabel("time [s]")
        panel_title(axis, title)
    axis = axes[0]
    axis.set_yscale("log")
    allv = np.concatenate(values)
    axis.set_ylim(allv.min() * 0.8, allv.max() * 1.15)
    ticks = [v for v in (1, 2, 5, 10, 20, 50, 100) if allv.min() * 0.8 <= v <= allv.max() * 1.15]
    axis.yaxis.set_major_locator(matplotlib.ticker.FixedLocator(ticks))
    axis.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g"))
    axis.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    axis.set_ylabel("attitude RMSE [deg]")
    return figure


# --- per run -----------------------------------------------------------------------------------

def runs_figure(summary):
    rng = np.random.default_rng(1)
    figure, axis = plt.subplots(figsize=(WIDTH, 2.8), layout="constrained")
    x = np.r_[np.arange(3), np.arange(3) + 3.6]
    top = 0
    for xi, n in zip(x, FILTERS + SMOOTHERS):
        v = np.asarray(summary[n]["rmse"], float)
        axis.scatter(xi + rng.uniform(-0.27, 0.27, len(v)), v, s=7, color=COLORS[n], alpha=0.6,
                     linewidths=0)
        median = np.median(v)
        axis.plot([xi - 0.32, xi + 0.32], [median] * 2, color=TRUTH, linewidth=1.8)
        axis.text(xi + 0.36, median, f"{median:.2f}", fontsize=FONT - 1, va="center")
        top = max(top, v.max())
    axis.axvline(np.mean(x[2:4]), color=MUTED, linewidth=0.8)
    for label, xc in (("filters", 1), ("smoothers", 4.6)):
        axis.text(xc, 1.01, label, color=MUTED, ha="center", va="bottom",
                  transform=axis.get_xaxis_transform())
    axis.set_xticks(x, FILTERS + SMOOTHERS)
    for tick, n in zip(axis.get_xticklabels(), FILTERS + SMOOTHERS):
        tick.set_color(COLORS[n])
        tick.set_fontweight("bold")
    axis.tick_params(axis="x", length=0)
    axis.set_xlim(-0.6, x[-1] + 0.7)
    axis.set_ylim(0, top * 1.08)
    axis.set_ylabel("position RMSE of a run [m]")
    tidy(axis)
    axis.grid(axis="x", visible=False)
    axis.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.8, label="median")],
                loc="upper right", **LEGEND)
    return figure


def smoothing_gain_figure(summaries):
    figure, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.6), layout="constrained")
    titles = ("Poor initialization", "Calibrated", "Realistic dive")
    for axis, summary, title in zip(axes, summaries, titles):
        pairs = PAIRS if title == titles[0] else PAIRS[:1]
        allv = []
        lines = []
        for f, s in pairs:
            x, y = np.asarray(summary[f]["rmse"], float), np.asarray(summary[s]["rmse"], float)
            axis.scatter(x, y, s=6, color=COLORS[s], alpha=0.55, linewidths=0)
            allv += [x, y]
            lines.append((s, int(np.sum(y < x))))
        allv = np.concatenate(allv)
        low, high = allv.min() / 1.3, allv.max() * 1.3
        axis.plot([low, high], [low, high], color=TRUTH, linewidth=0.7)
        axis.set_xscale("log")
        axis.set_yscale("log")
        axis.set_xlim(low, high)
        axis.set_ylim(low, high)
        axis.set_aspect("equal")
        for ax_ in (axis.xaxis, axis.yaxis):
            ticks = [v for d in range(-2, 3) for v in (1 * 10.0 ** d, 2 * 10.0 ** d, 5 * 10.0 ** d)
                     if low <= v <= high]
            ax_.set_major_locator(matplotlib.ticker.FixedLocator(ticks))
            ax_.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g"))
            ax_.set_minor_formatter(matplotlib.ticker.NullFormatter())
        if len(lines) > 1:
            axis.text(0.04, 0.96, "smoother better in", fontsize=FONT - 1, va="top",
                      transform=axis.transAxes)
            for i, (s, k) in enumerate(lines):
                axis.text(0.04, 0.86 - 0.1 * i, f"{s} {k} of {summary['runs']}", color=COLORS[s],
                          fontweight="bold", fontsize=FONT - 1, va="top", transform=axis.transAxes)
        else:
            s, k = lines[0]
            axis.text(0.04, 0.96, f"smoother better\nin {k} of {summary['runs']} runs",
                      color=COLORS[s], fontweight="bold", fontsize=FONT - 1, va="top",
                      transform=axis.transAxes)
        tidy(axis)
        axis.set_xlabel("filter RMSE [m]")
        panel_title(axis, title)
    axes[0].set_ylabel("smoother RMSE [m]")
    return figure


# --- seed 42, calibrated -----------------------------------------------------------------------

def read_run(case, names):
    data = case_dir(case) / "data"
    runs = {}
    for n in names:
        file, kind = FILES[n]
        columns = [f"x_{kind}_{i}" for i in range(3)] + [f"P_{kind}_{i}_{i}" for i in range(3)]
        table = pd.read_csv(data / f"{file}.csv", usecols=columns)
        runs[n] = (table[columns[:3]].to_numpy(), table[columns[3:]].to_numpy())
    return runs


def path_zoom_figure(summary, truth, runs):
    t, mask = outage(summary)
    names = FILTERS + SMOOTHERS
    filter_error = np.linalg.norm(np.mean([runs[n][0] for n in FILTERS], axis=0) - truth, axis=1)
    k = np.flatnonzero(mask)[np.argmax(filter_error[mask])]
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH + 0.2, 3.3), layout="constrained",
                                gridspec_kw={"width_ratios": (1, 1.15)})
    axis = axes[0]
    axis.plot(truth[:, 1], truth[:, 0], color=TRUTH, linewidth=1.0, zorder=3)
    for n in names:
        axis.plot(runs[n][0][:, 1], runs[n][0][:, 0], color=COLORS[n], linewidth=0.8, zorder=2)
    half = 2.5
    axis.add_patch(Rectangle((truth[k, 1] - half, truth[k, 0] - half), 2 * half, 2 * half,
                             fill=False, edgecolor=TRUTH, linewidth=0.8, zorder=4))
    axis.text(truth[k, 1] + half + 1, truth[k, 0] + half + 1, "zoom", fontsize=FONT - 1,
              color=TRUTH)
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    axis.set_ylabel("north [m]")
    panel_title(axis, "The whole path")
    tidy(axis)

    axis = axes[1]
    window = np.abs(t - t[k]) <= 2.0
    axis.plot(truth[window, 1], truth[window, 0], color=TRUTH, linewidth=1.0, zorder=3)
    axis.plot(truth[k, 1], truth[k, 0], "o", color=TRUTH, markersize=4, zorder=5)
    for n in names:
        axis.plot(runs[n][0][window, 1], runs[n][0][window, 0], color=COLORS[n], linewidth=1.0,
                  zorder=2)
    for group, label, y in ((SMOOTHERS, "smoothers", 0.95), (FILTERS, "filters", 0.06)):
        mean = np.mean([runs[n][0][k] for n in group], axis=0)
        off = np.linalg.norm(mean[:2] - truth[k, :2])
        axis.plot([truth[k, 1], mean[1]], [truth[k, 0], mean[0]], color=COLORS[group[1]],
                  linewidth=0.9, linestyle=(0, (1, 1.2)), zorder=4)
        axis.plot(mean[1], mean[0], "o", color=COLORS[group[1]], markersize=3.5, zorder=5)
        axis.text(0.04, y, f"{label}, {off:.2f} m off", ha="left", va="top" if y > 0.5 else "bottom",
                  color=COLORS[group[1]], fontweight="bold", fontsize=FONT - 0.5,
                  transform=axis.transAxes)
    points = np.r_[truth[k, :2][None], [runs[n][0][k, :2] for n in names]]
    center = points.mean(axis=0)
    span = max(np.ptp(points, axis=0).max() * 0.85, 1.5) + 0.8
    axis.set_xlim(center[1] - span, center[1] + span)
    axis.set_ylim(center[0] - span, center[0] + span)
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    panel_title(axis, f"{t[k] - summary['denied'][0]:.0f} s into the dive")
    tidy(axis)
    figure.legend(handles=[Line2D([], [], color=TRUTH, marker="o", markersize=3.5, linewidth=1.0,
                                  label="truth")]
                  + [Line2D([], [], color=COLORS[n], linewidth=1.6, label=n) for n in names],
                  loc="outside lower center", ncol=7, **{**LEGEND, "handlelength": 1.4,
                                                          "columnspacing": 1.2})
    return figure


def single_run_band_figure(summary, truth, runs, names):
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 3, figsize=(WIDTH, 5.2), sharex=True, layout="constrained")
    every = max(1, int(round(0.1 / summary["dt"])))
    limit_ne = max(np.max(np.abs(runs[n][0][:, :2] - truth[:, :2])) for n in names)
    limit_ne = max(limit_ne, max(np.max(1.96 * np.sqrt(runs[n][1][:, :2])) for n in names)) * 1.08
    limit_d = max(max(np.max(np.abs(runs[n][0][:, 2] - truth[:, 2])) for n in names),
                  max(np.max(1.96 * np.sqrt(runs[n][1][:, 2])) for n in names)) * 1.15
    for row, n in enumerate(names):
        estimate, variance = runs[n]
        for col, label in enumerate(("north", "east", "down")):
            axis = axes[row, col]
            style_time(axis, summary)
            band = 1.96 * np.sqrt(variance[::every, col])
            axis.fill_between(t[::every], -band, band, color="#CFCBC4", linewidth=0, zorder=1)
            axis.axhline(0, color=TRUTH, linewidth=0.7, zorder=2)
            axis.plot(t[::every], (estimate - truth)[::every, col], color=COLORS[n],
                      linewidth=0.9, zorder=3)
            limit = limit_d if col == 2 else limit_ne
            axis.set_ylim(-limit, limit)
            if row == 0:
                axis.set_title(label, loc="left", fontweight="bold", pad=4)
            if row == 2:
                axis.set_xlabel("time [s]")
        axes[row, 0].set_ylabel(f"{n}\nerror [m]", color=COLORS[n], fontweight="bold")
    figure.legend(handles=[Patch(color="#CFCBC4", label="reported 95 % band"),
                           Patch(color=DENIED, label="GNSS denied")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


# --- method chapter, poor initialization -------------------------------------------------------

def peak_from_yaw_figure(summary, position):
    t, mask = outage(summary)
    first = np.argmax(mask)
    after = t >= t[first]
    distance = np.linalg.norm(position[:, :2] - position[first, :2], axis=1)
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.7), sharey=True, layout="constrained")
    for axis, n in zip(axes, ("EKF", "UKF")):
        style_time(axis, summary, label_denied=True)
        tt, v = thin(t, summary[n]["rmse_t"], squared=True)
        axis.plot(tt, v, color=COLORS[n], linewidth=1.6)
        product = np.where(after, np.radians(summary[n]["yaw_rmse_t"]) * distance, np.nan)
        tt, p = thin(t, product)
        axis.plot(tt, p, color=TRUTH, linewidth=1.0, linestyle=DASHED)
        axis.set_title(n, loc="left", fontweight="bold", color=COLORS[n], pad=12)
        axis.set_xlabel("time [s]")
        axis.set_ylim(0, None)
    axes[0].set_ylabel("position error [m]")
    figure.legend(handles=[Line2D([], [], color=MUTED, linewidth=1.4, label="position RMSE"),
                           Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED,
                                  label="yaw RMSE × distance from where GNSS was lost")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


def overconfidence_figure(summary):
    """Actual over reported position error, filters left and smoothers right. The curves are
    averaged over 1 s, the RMSE and the reported spread as squares, so the shape reads at a
    glance. The peak of each estimator during the outage is marked and labelled beside it."""
    from matplotlib import patheffects

    t, _ = outage(summary)
    start, end = summary["denied"]
    block = int(round(1.0 / summary["dt"]))
    n = len(t) // block * block
    tt = t[:n].reshape(-1, block).mean(axis=1)
    halo = [patheffects.withStroke(linewidth=3, foreground="white")]
    # labels sit beside their peak; the IEKS peak is close to 1 so its label goes below,
    # in the empty space under the consistent line
    beside = {"EKF", "UKF", "ERTS", "URTSS"}
    near = {"IEKF": (5, 4, "left", "bottom"), "IEKS": (4, -6, "left", "top")}
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    top = 0
    spikes = []
    for axis, (title, names) in zip(axes, (("Filters", FILTERS), ("Smoothers", SMOOTHERS))):
        style_time(axis, summary, label_denied=True)
        axis.axhline(1.0, color=TRUTH, linewidth=0.8, linestyle=DASHED, zorder=1)
        for name in names:
            r2 = (summary[name]["rmse_t"][:n] ** 2).reshape(-1, block).mean(axis=1)
            s2 = (summary[name]["sigma_t"][:n] ** 2).reshape(-1, block).mean(axis=1)
            ratio = np.sqrt(r2 / s2)
            axis.plot(tt, ratio, color=COLORS[name], linewidth=1.8, zorder=2)
            inside = np.flatnonzero((tt >= start) & (tt < end))
            k = inside[np.argmax(ratio[inside])]
            axis.plot(tt[k], ratio[k], "o", color=COLORS[name], markersize=5, zorder=4,
                      markeredgecolor="white", markeredgewidth=0.9)
            label = f"{name} {ratio[k]:.1f}×"
            style = dict(color=COLORS[name], fontweight="bold", fontsize=FONT - 0.5, zorder=5,
                         path_effects=halo)
            if name in beside:
                axis.annotate(label, (tt[k], ratio[k]), xytext=(8, 2),
                              textcoords="offset points", ha="left", va="bottom", **style)
            else:
                dx, dy, ha, va = near[name]
                axis.annotate(label, (tt[k], ratio[k]), xytext=(dx, dy),
                              textcoords="offset points", ha=ha, va=va, **style)
            top = max(top, ratio[inside].max())
            if ratio[:inside[0]].max() > np.ceil(top) + 1:
                early = int(np.argmax(ratio[:inside[0]]))
                spikes.append((axis, tt[early], ratio[early], COLORS[name]))
        axis.set_xlabel("time [s]")
        panel_title(axis, title, pad=12)
    ceiling = np.ceil(top) + 1
    axes[0].set_ylim(0, ceiling)
    axes[0].yaxis.set_major_locator(matplotlib.ticker.MultipleLocator(2))
    axes[0].yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g×"))
    for axis, x, value, color in spikes:
        # the start-up transient above the axis, cut and labelled with its height
        axis.annotate(f"{value:.0f}× at start", (x, ceiling), xytext=(6, -2),
                      textcoords="offset points", ha="left", va="top", color=color,
                      fontsize=FONT - 2, path_effects=halo, zorder=5)
    axes[0].text(150, 0.92, "consistent", color=TRUTH, fontsize=FONT - 1.5, ha="center",
                 va="top", path_effects=halo, zorder=5)
    axes[0].set_ylabel("actual / reported error")
    return figure


# --- seed 42, the figures added on 5 December -------------------------------------------------

def first_fix_after(case, summary):
    """Time step of the first GNSS fix at or after the end of the outage."""
    steps = pd.read_csv(case_dir(case) / "data/ekf_gnss_fixes.csv", usecols=["timestep"])["timestep"]
    end = summary["denied"][1] / summary["dt"]
    return int(steps[steps >= end - 0.5].iloc[0])


def poor_zoom_figure(summary, truth, runs):
    """The smoothed paths of one poor run from above, and a zoom on the largest ERTS error."""
    t, mask = outage(summary)
    names = SMOOTHERS
    error = np.linalg.norm(runs["ERTS"][0][:, :2] - truth[:, :2], axis=1)
    k = np.flatnonzero(mask)[np.argmax(error[mask])]
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 3.6), layout="constrained",
                                gridspec_kw={"width_ratios": (1, 1.05)})
    axis = axes[0]
    axis.plot(truth[:, 1], truth[:, 0], color=TRUTH, linewidth=1.0, zorder=3)
    for n in names:
        axis.plot(runs[n][0][:, 1], runs[n][0][:, 0], color=COLORS[n], linewidth=0.8, zorder=2)
    # the zoom frames the truth and the estimates near it; one far off (the URTSS of seed 42,
    # its worst run of the 100) is labelled as outside instead of setting the frame
    near = [n for n in names if np.linalg.norm(runs[n][0][k, :2] - truth[k, :2])
            <= 2.5 * np.median([np.linalg.norm(runs[m][0][k, :2] - truth[k, :2]) for m in names])]
    points = np.r_[truth[k, :2][None], [runs[n][0][k, :2] for n in near]]
    center = 0.5 * (points.min(axis=0) + points.max(axis=0))
    span = 0.5 * np.ptp(points, axis=0).max() + 4.0
    axis.add_patch(Rectangle((center[1] - span, center[0] - span), 2 * span, 2 * span,
                             fill=False, edgecolor=TRUTH, linewidth=0.8, zorder=4))
    axis.text(center[1] + span + 1.5, center[0] + span - 2, "zoom", fontsize=FONT - 1, color=TRUTH,
              va="top")
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    axis.set_ylabel("north [m]")
    panel_title(axis, "The whole path")
    tidy(axis)

    axis = axes[1]
    for n in (None,) + names:
        path = truth if n is None else runs[n][0]
        axis.plot(path[:, 1], path[:, 0], color=TRUTH if n is None else COLORS[n],
                  linewidth=1.2 if n is None else 1.6, zorder=3 if n is None else 2)
    axis.plot(truth[k, 1], truth[k, 0], "o", color=TRUTH, markersize=4, zorder=5)
    labels = []
    for n in names:
        p = runs[n][0][k]
        off = np.linalg.norm(p[:2] - truth[k, :2])
        axis.plot([truth[k, 1], p[1]], [truth[k, 0], p[0]], color=COLORS[n], linewidth=0.8,
                  linestyle=(0, (1, 1.2)), zorder=4)
        axis.plot(p[1], p[0], "o", color=COLORS[n], markersize=5, zorder=5)
        labels.append((n, p, off))
    labels.sort(key=lambda item: -item[1][0])
    for i, (n, p, off) in enumerate(labels):
        outside = "" if n in near else ", outside the zoom"
        axis.text(0.04, 0.96 - 0.09 * i, f"{n}  {off:.0f} m off{outside}", color=COLORS[n],
                  fontweight="bold", fontsize=FONT - 0.5, va="top", transform=axis.transAxes,
                  path_effects=[matplotlib.patheffects.withStroke(linewidth=2.5, foreground="white")])
    axis.set_xlim(center[1] - span, center[1] + span)
    axis.set_ylim(center[0] - span, center[0] + span)
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    panel_title(axis, f"{t[k] - summary['denied'][0]:.0f} s into the dive")
    tidy(axis)
    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.2, label="truth")]
                  + [Line2D([], [], color=COLORS[n], linewidth=1.8, label=n) for n in names],
                  loc="outside lower center", ncol=4, **{**LEGEND, "handlelength": 1.6})
    return figure


def poor_bands_figure(summary, truth, runs):
    """North and east error of the ERTS and IEKS in one poor run, with their 95% band."""
    t = time_axis(summary)
    names = ("ERTS", "IEKS")
    every = max(1, int(round(0.1 / summary["dt"])))
    figure, axes = plt.subplots(2, 2, figsize=(WIDTH, 3.8), sharex=True, layout="constrained")
    for col, label in enumerate(("north", "east")):
        limit = max(max(np.max(np.abs(runs[n][0][:, col] - truth[:, col])) for n in names),
                    max(np.max(1.96 * np.sqrt(runs[n][1][:, col])) for n in names)) * 1.08
        for row, n in enumerate(names):
            estimate, variance = runs[n]
            axis = axes[row, col]
            style_time(axis, summary)
            band = 1.96 * np.sqrt(variance[::every, col])
            axis.fill_between(t[::every], -band, band, color="#CFCBC4", linewidth=0, zorder=1)
            axis.axhline(0, color=TRUTH, linewidth=0.7, zorder=2)
            axis.plot(t[::every], (estimate - truth)[::every, col], color=COLORS[n],
                      linewidth=1.1, zorder=3)
            axis.set_ylim(-limit, limit)
            if row == 0:
                axis.set_title(label, loc="left", fontweight="bold", pad=4)
            else:
                axis.set_xlabel("time [s]")
            if col == 0:
                axis.set_ylabel(f"{n}\nerror [m]", color=COLORS[n], fontweight="bold")
    figure.legend(handles=[Patch(color="#CFCBC4", label="reported 95 % band"),
                           Patch(color=DENIED, label="GNSS denied")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


def surfacing_zoom_figure(summary, truth, runs, predicted, fix):
    """The calibrated run from above, and a zoom on the first GNSS fix after the outage: the
    filters jump back at the fix, the smoothers pass through it."""
    t = time_axis(summary)
    names = FILTERS + SMOOTHERS
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 3.6), layout="constrained",
                                gridspec_kw={"width_ratios": (1, 1.05)})
    axis = axes[0]
    axis.plot(truth[:, 1], truth[:, 0], color=TRUTH, linewidth=1.0, zorder=3)
    for n in names:
        axis.plot(runs[n][0][:, 1], runs[n][0][:, 0], color=COLORS[n], linewidth=0.8, zorder=2)
    half = 2.0
    axis.add_patch(Rectangle((truth[fix, 1] - half, truth[fix, 0] - half), 2 * half, 2 * half,
                             fill=False, edgecolor=TRUTH, linewidth=0.8, zorder=4))
    axis.text(truth[fix, 1] + half + 1, truth[fix, 0] + half + 1, "zoom", fontsize=FONT - 1,
              color=TRUTH)
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    axis.set_ylabel("north [m]")
    panel_title(axis, "The whole path")
    tidy(axis)

    axis = axes[1]
    window = np.abs(t - t[fix]) <= 1.0
    axis.plot(truth[window, 1], truth[window, 0], color=TRUTH, linewidth=1.2, zorder=3)
    axis.plot(truth[fix, 1], truth[fix, 0], "^", markersize=7, markerfacecolor="white",
              markeredgecolor=TRUTH, zorder=6)
    for n in names:
        axis.plot(runs[n][0][window, 1], runs[n][0][window, 0], color=COLORS[n],
                  linewidth=1.4, zorder=2)
    before = np.mean([predicted[n][fix, :2] for n in FILTERS], axis=0)
    after = np.mean([runs[n][0][fix, :2] for n in FILTERS], axis=0)
    jump = np.linalg.norm(after - before)
    axis.annotate("", xy=(after[1], after[0]), xytext=(before[1], before[0]),
                  arrowprops=dict(arrowstyle="-|>", color=TRUTH, linewidth=0.9, shrinkA=0,
                                  shrinkB=0), zorder=7)
    axis.text(0.04, 0.06, f"filters jump {jump:.1f} m", color=COLORS["UKF"], fontweight="bold",
              fontsize=FONT - 0.5, transform=axis.transAxes,
              path_effects=[matplotlib.patheffects.withStroke(linewidth=2.5, foreground="white")])
    points = np.r_[truth[window, :2], before[None], after[None]]
    center = 0.5 * (points.min(axis=0) + points.max(axis=0))
    span = 0.55 * np.ptp(points, axis=0).max() + 0.2
    axis.set_xlim(center[1] - span, center[1] + span)
    axis.set_ylim(center[0] - span, center[0] + span)
    axis.set_aspect("equal")
    axis.set_xlabel("east [m]")
    panel_title(axis, "Where GNSS comes back")
    tidy(axis)
    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.2, label="truth"),
                           Line2D([], [], color=TRUTH, marker="^", markerfacecolor="white",
                                  linestyle="none", markersize=6, label="first fix")]
                  + [Line2D([], [], color=COLORS[n], linewidth=1.8, label=n) for n in names],
                  loc="outside lower center", ncol=4, **{**LEGEND, "handlelength": 1.6})
    return figure


def read_predicted(case, names):
    data = case_dir(case) / "data"
    out = {}
    for n in names:
        file, _ = FILES[n]
        columns = [f"x_predicted_{i}" for i in range(3)]
        out[n] = pd.read_csv(data / f"{file}.csv", usecols=columns)[columns].to_numpy()
    return out


def main():
    arguments = sys.argv[1:]
    out = Path.home() / "Desktop/regenerate/generated"
    if "--out" in arguments:
        out = Path(arguments[arguments.index("--out") + 1])
    s = {k: load(case_dir(k)) for k in CASES}
    position = {k: truth_position(k) for k in CASES}
    results, method = out / "3D", out / "3d_dive"

    save(drift_figure(s["poor"], position["poor"], (1, 2, 5)),
         results / "poor_drift_filters_and_smoothers.pdf")
    save(drift_figure(s["calibrated"], position["calibrated"], (0.1, 0.2, 0.5, 1)),
         results / "calibrated_drift_filters_and_smoothers.pdf")
    save(poor_path_figure(s["poor"], position["poor"]), results / "poor_mean_error_along_path_3d.pdf")
    save(benign_path_figure((s["calibrated"], s["realistic"]),
                            (position["calibrated"], position["realistic"])),
         results / "benign_mean_error_along_path_3d.pdf")
    save(yaw_figure(s["poor"]), results / "poor_yaw_vs_reported.pdf")
    save(attitude_start_figure(s["poor"]), results / "poor_attitude_start.pdf")
    save(runs_figure(s["calibrated"]), results / "calibrated_runs_all_six.pdf")
    save(runs_figure(s["realistic"]), results / "realistic_runs_all_six.pdf")
    save(smoothing_gain_figure((s["poor"], s["calibrated"], s["realistic"])),
         results / "smoothing_gain_per_run.pdf")
    save(peak_from_yaw_figure(s["poor"], position["poor"]), method / "poor_peak_from_yaw.pdf")
    save(overconfidence_figure(s["poor"]), method / "poor_overconfidence_all_six.pdf")

    runs = read_run("calibrated", FILTERS + SMOOTHERS)
    truth = position["calibrated"]
    save(path_zoom_figure(s["calibrated"], truth, runs), results / "calibrated_path_zoom.pdf")
    save(single_run_band_figure(s["calibrated"], truth, runs, FILTERS),
         method / "calibrated_single_run_position_filters.pdf")
    save(single_run_band_figure(s["calibrated"], truth, runs, SMOOTHERS),
         method / "calibrated_single_run_position_smoothers.pdf")
    save(surfacing_zoom_figure(s["calibrated"], truth, runs, read_predicted("calibrated", FILTERS),
                               first_fix_after("calibrated", s["calibrated"])),
         results / "calibrated_surfacing_zoom.pdf")

    poor_runs = read_run("poor", SMOOTHERS)
    save(poor_zoom_figure(s["poor"], position["poor"], poor_runs),
         results / "poor_trajectories_zoom.pdf")
    save(poor_bands_figure(s["poor"], position["poor"], poor_runs),
         results / "poor_single_run_bands.pdf")


if __name__ == "__main__":
    main()
