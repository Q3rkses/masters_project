#!/usr/bin/env python3
"""More views of the 3-D INS results: the phases of the dive, every axis of the error, the
biases, the measurement consistency, what the smoother adds, and single-run paths.

usage: plot_ins3d_views.py [--out DIR] poor_case calibrated_case realistic_case

From the Monte Carlo summaries (monte_carlo_ins_3d.py), written to out_dir:

    phases_table.tex/.pdf     position RMSE, attitude RMSE and position ANEES before, during and
                              after the GNSS outage, every estimator in every case
    phases.pdf                the same as a figure, one column per case
    smoother_gain.pdf         smoother RMSE over filter RMSE in time, one column per case
    anis.pdf                  ANIS over its expected value, per sensor and filter, per case
    bias_learning.pdf         accelerometer and gyro bias RMSE over time, per case
    <case>/axes_<family>.pdf  RMSE against the reported standard deviation for every axis of
                              position, velocity and attitude

and from the single run in <case>/data (seed 42), to out_dir/<case>/:

    path_plan.pdf             path from above, one column per family, and a zoom on the
                              moment of the largest filter error with the 95% ellipses
    paths_3d.pdf              the paths in 3-D, extended and iterated, filter and smoother
    errors_<family>.pdf       error per axis with the reported 95% band, filter and smoother
    biases.pdf                true and estimated accelerometer and gyro biases

The figures that put the cases side by side use the first WINDOW seconds of each, so the long
dive is read on the same window as the others. Figures of one case use the whole run.
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from matplotlib.patches import Ellipse, Rectangle
from matplotlib.ticker import FixedLocator
from scipy.stats import chi2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402
from plot_ins3d_method_comparison import (COLORS, DASHED, FONT, LEGEND, MUTED, TRUTH,  # noqa: E402
                                          WIDTH, compile_table, paths_figure, style_time,
                                          time_axis)
from plot_ins3d_monte_carlo import (FAMILIES, NAMES, WINDOW, auto_log_axis, crop, load,  # noqa: E402
                                    log_ticks, thin, width)

CASE_TITLES = ("Poor initialization", "Calibrated", "Realistic dive")
WINDOW_TITLES = ("Poor initialization", "Calibrated", "Realistic, 0–300 s")
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
PREFIX = {"EKF": ("ekf_", "filter", "updated"), "ERTS": ("ekf_", "smoother", "smoothed"),
          "UKF": ("ukf_", "filter", "updated"), "URTSS": ("ukf_", "smoother", "smoothed"),
          "IEKF": ("ieks_", "filter", "updated"), "IEKS": ("ieks_", "smoother", "smoothed")}
SENSOR_ORDER = ("GNSS", "magnetometer", "DVL", "altimeter")
SENSOR_DIM = {"GNSS": 3, "magnetometer": 1, "DVL": 3, "altimeter": 1}
AXES = ((("north", 0), ("east", 1), ("down", 2)),
        (("north", 3), ("east", 4), ("down", 5)),
        (("roll", 6), ("pitch", 7), ("yaw", 8)))
ROW_UNITS = (("position [m]", 1.0), ("velocity [m/s]", 1.0), ("attitude [deg]", np.degrees(1.0)))


def tidy(axis):
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.spines[["top", "right"]].set_visible(False)


def legend(figure, names, rows=(), ncol=None):
    entries = [Line2D([], [], color=COLORS[n], linewidth=width(n) + 0.4, label=n) for n in names]
    entries += list(rows)
    figure.legend(handles=entries, loc="outside upper center", ncol=ncol or len(entries),
                  **{**LEGEND, "handlelength": 1.6, "columnspacing": 1.2})


# --- phases -----------------------------------------------------------------------------------

def phases(summary):
    """(label, mask) of before, during and after the outage"""
    t = time_axis(summary)
    start, end = summary["denied"]
    return ((f"GNSS, 0–{start:g} s", t < start),
            (f"denied, {start:g}–{end:g} s", (t >= start) & (t < end)),
            (f"GNSS, {end:g}–{t[-1] + summary['dt']:g} s", t >= end))


def phase_values(summary, name, mask):
    """position RMSE, attitude RMSE, position ANEES and position RMSE over the reported
    spread, over all runs and the timesteps of the mask"""
    e = summary[name]
    rmse = np.sqrt(np.mean(e["rmse_t"][mask] ** 2))
    return (rmse, np.sqrt(np.mean(e["attitude_rmse_t"][mask] ** 2)),
            np.nanmean(e["nees_position_t"][mask]),
            rmse / np.sqrt(np.mean(e["sigma_t"][mask] ** 2)))


def number(value):
    return f"{value:.3f}" if value < 1 else f"{value:.2f}" if value < 100 else f"{value:.0f}"


def phases_table(summaries):
    lines = [r"\begin{table}[htbp]", r"  \centering", r"  \small", r"  \setlength{\tabcolsep}{4pt}",
             r"  \caption[3D INS, before, during and after the GNSS outage]{Position RMSE [m],"
             r" attitude RMSE [deg] and position ANEES (expected 3) in the three phases of the"
             r" dive, over all 100 runs and the timesteps of the phase. The realistic dive is denied"
             r" from 60 to 1740 s.}",
             r"  \label{tab:ins3d_phases}",
             r"  \begin{tabular}{ll rrr rrr rrr}", r"    \toprule",
             r"    & & \multicolumn{3}{c}{before the outage} & \multicolumn{3}{c}{GNSS denied}"
             r" & \multicolumn{3}{c}{after the outage} \\",
             r"    \cmidrule(lr){3-5} \cmidrule(lr){6-8} \cmidrule(l){9-11}",
             r"    case & & pos. & att. & ANEES & pos. & att. & ANEES & pos. & att. & ANEES \\"]
    for summary, title in zip(summaries, CASE_TITLES):
        lines.append(r"    \midrule")
        masks = [mask for _, mask in phases(summary)]
        for i, name in enumerate(FILTERS + SMOOTHERS):
            cells = []
            for mask in masks:
                rmse, att, anees, _ = phase_values(summary, name, mask)
                cells += [number(rmse), number(att), f"{anees:.2f}"]
            lines.append(f"    {title if i == 0 else ''} & {name} & {' & '.join(cells)} \\\\")
            if i == 2:
                lines.append(r"    \cmidrule(l){2-11}")
    lines += [r"    \bottomrule", r"  \end{tabular}", r"\end{table}"]
    return "\n".join(lines) + "\n"


def phases_figure(summaries):
    """One column per case, one row per metric, the three phases along x."""
    metrics = (("position RMSE [m]", 0, None), ("attitude RMSE [deg]", 1, None),
               ("position ANEES", 2, 3))
    figure, axes = plt.subplots(3, 3, figsize=(WIDTH, 5.6), layout="constrained")
    offsets = dict(zip(NAMES, np.linspace(-0.16, 0.16, len(NAMES))))
    for col, (summary, title) in enumerate(zip(summaries, CASE_TITLES)):
        parts = phases(summary)
        x = np.arange(len(parts))
        for row, (label, index, expected) in enumerate(metrics):
            axis = axes[row, col]
            values = []
            for name in NAMES:
                v = np.array([phase_values(summary, name, mask)[index] for _, mask in parts])
                axis.plot(x + offsets[name], v, color=COLORS[name], linewidth=width(name),
                          marker="o", markersize=3.8, markeredgecolor="white",
                          markeredgewidth=0.5, zorder=3)
                values.append(v)
            if expected is not None:
                axis.axhline(expected, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=1)
                values.append(np.array([expected * 0.8]))
            auto_log_axis(axis, values)
            if expected is not None:
                low, high = axis.get_ylim()
                axis.yaxis.set_major_locator(FixedLocator(
                    [v for v in (1, 2, 3, 5, 10, 20, 50, 100) if low <= v <= high]))
            axis.set_xticks(x, ["before", "denied", "after"] if row == 2 else [])
            axis.set_xlim(-0.4, len(parts) - 0.6)
            axis.grid(axis="y", color=MUTED, alpha=0.25, linewidth=0.5)
            axis.spines[["top", "right"]].set_visible(False)
            if col == 0:
                axis.set_ylabel(label)
        axes[0, col].set_title(title, loc="left", fontweight="bold")
    legend(figure, NAMES)
    return figure


# --- what the smoother adds -------------------------------------------------------------------

def smoother_gain_figure(summaries):
    """Smoother RMSE over filter RMSE of the same family, below 1 the smoother is better."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.0), sharey="row", layout="constrained")
    rows = (("position", "rmse_t"), ("attitude", "attitude_rmse_t"))
    for col, (summary, title) in enumerate(zip(summaries, WINDOW_TITLES)):
        summary = crop(summary, WINDOW)
        t = time_axis(summary)
        for row, (label, key) in enumerate(rows):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            axis.axhline(1.0, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=2)
            for _, f, s in FAMILIES:
                tt, filtered = thin(t, summary[f][key], squared=True)
                _, smoothed = thin(t, summary[s][key], squared=True)
                axis.plot(tt, smoothed / filtered, color=COLORS[s], linewidth=width(s), zorder=3)
            axis.set_ylim(0, 1.3)
            axis.set_xlim(t[0], t[-1])
            if row == 1:
                axis.set_xlabel("time [s]")
            if col == 0:
                axis.set_ylabel(f"{label} RMSE,\nsmoother / filter")
        axes[0, col].set_title(title, loc="left", fontweight="bold", pad=12)
    legend(figure, SMOOTHERS, [Line2D([], [], color=TRUTH, linewidth=0.7, linestyle=DASHED,
                                      label="no gain")])
    return figure


# --- measurement consistency ------------------------------------------------------------------

def anis_figure(summaries):
    """ANIS over its expected value, the mean over the runs with its 95% interval. Above 1
    the filter is surprised by the measurements, its covariance is too small."""
    figure, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.6), sharey=True, sharex=True,
                                layout="constrained")
    y = np.arange(len(SENSOR_ORDER))[::-1]
    values = [np.array([0.8, 1.25])]
    offsets = dict(zip(FILTERS, (0.2, 0.0, -0.2)))
    for axis, summary, title in zip(axes, summaries, CASE_TITLES):
        for name in FILTERS:
            for row, sensor in zip(y, SENSOR_ORDER):
                mean, low, high = mc.t_interval(np.asarray(summary["nis"][(name, sensor)], float))
                dim = SENSOR_DIM[sensor]
                axis.plot([low / dim, high / dim], [row + offsets[name]] * 2, color=COLORS[name],
                          linewidth=1.6, alpha=0.6, solid_capstyle="butt", zorder=2)
                axis.plot(mean / dim, row + offsets[name], "o", color=COLORS[name], markersize=4,
                          markeredgecolor="white", markeredgewidth=0.5, zorder=3)
                values.append(np.array([low / dim, high / dim]))
        axis.axvline(1.0, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=1)
        axis.set_yticks(y, SENSOR_ORDER)
        axis.set_ylim(y[-1] - 0.5, y[0] + 0.5)
        axis.grid(axis="x", color=MUTED, alpha=0.25, linewidth=0.5)
        axis.spines[["top", "right"]].set_visible(False)
        axis.set_title(title, loc="left", fontweight="bold")
        axis.set_xlabel("ANIS / expected")
    # one scale for all three, so a consistent case reads as dots on the line
    auto_log_axis(axes[0], values, axis_name="x")
    legend(figure, FILTERS, [Line2D([], [], color=TRUTH, linewidth=0.7, linestyle=DASHED,
                                    label="consistent")])
    return figure


# --- biases -----------------------------------------------------------------------------------

def bias_learning_figure(summaries):
    """Bias RMSE over the three axes in physical units, one column per case with its own
    scale. The poor case starts from a wide prior, the two others from a calibration."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.0), layout="constrained")
    rows = (("accel. bias RMSE [mg]", slice(9, 12), 1e3 / 9.81),
            ("gyro bias RMSE [deg/h]", slice(12, 15), np.degrees(1.0) * 3600))
    for col, (summary, title) in enumerate(zip(summaries, WINDOW_TITLES)):
        summary = crop(summary, WINDOW)
        t = time_axis(summary)
        for row, (label, block, scale) in enumerate(rows):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            curves = []
            for name in NAMES:
                e = summary[name]
                rmse = np.sqrt(np.sum(e["component_rmse_t"][:, block] ** 2, axis=1)) * scale
                tt, v = thin(t, rmse, squared=True)
                axis.plot(tt, v, color=COLORS[name], linewidth=width(name), zorder=3)
                curves.append(v)
            auto_log_axis(axis, curves)
            axis.set_xlim(t[0], t[-1])
            if row == 1:
                axis.set_xlabel("time [s]")
            if col == 0:
                axis.set_ylabel(label)
        axes[0, col].set_title(title, loc="left", fontweight="bold", pad=12)
    legend(figure, NAMES)
    return figure


# --- every axis of one family -----------------------------------------------------------------

def axes_figure(summary, family):
    """RMSE (solid) against the reported standard deviation (dashed) for each axis, the filter
    and smoother of one family."""
    _, f, s = next(fam for fam in FAMILIES if fam[0] == family)
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 3, figsize=(WIDTH, 5.6), sharex=True, sharey="row",
                                layout="constrained")
    for row, ((unit_label, scale), components) in enumerate(zip(ROW_UNITS, AXES)):
        curves = []
        for col, (label, index) in enumerate(components):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            for name in (f, s):
                for key, style in (("component_rmse_t", "-"), ("component_sigma_t", DASHED)):
                    tt, v = thin(t, summary[name][key][:, index] * scale, squared=True)
                    axis.plot(tt, v, color=COLORS[name], linestyle=style,
                              linewidth=width(name) - (0.2 if style != "-" else 0))
                    curves.append(v)
            axis.set_title(label, loc="left", fontsize=FONT, pad=12 if row == 0 else 3)
            if row == 2:
                axis.set_xlabel("time [s]")
        auto_log_axis(axes[row, 0], curves)
        axes[row, 0].set_ylabel(unit_label)
    axes[0, 0].set_xlim(t[0], t[-1])
    legend(figure, (f, s), [Line2D([], [], color=TRUTH, linewidth=1.0, label="RMSE"),
                            Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED,
                                   label="reported std.")])
    return figure


# --- single run -------------------------------------------------------------------------------

COMPACT_RUN = "single_run.npz"


def read_run(data, names):
    """truth and, per estimator, the state and the diagonal of the covariance, plus its
    north-east cross term for the ellipses. Only those columns are read, the files of a long
    dive are large. A single_run.npz written by save_compact_run is read instead when there
    is one, it holds the same columns at a fraction of the size."""
    if (data / COMPACT_RUN).exists():
        stored = np.load(data / COMPACT_RUN)
        truth = stored["truth"].astype(float)
        runs = {}
        for name in names:
            x = stored[f"{name}_x"].astype(float)
            runs[name] = {"x": x, "variance": stored[f"{name}_variance"].astype(float),
                          "cross": stored[f"{name}_cross"].astype(float),
                          "error": mc.error_state(truth, x)}
        return truth, runs
    truth = pd.read_csv(data / "truth.csv").to_numpy()[:, 1:mc.STATE_DIM + 1]
    runs = {}
    for name in names:
        prefix, file, kind = PREFIX[name]
        columns = [f"x_{kind}_{i}" for i in range(mc.STATE_DIM)] + \
                  [f"P_{kind}_{i}_{i}" for i in range(mc.ERROR_DIM)] + [f"P_{kind}_0_1"]
        table = pd.read_csv(data / f"{prefix}{file}.csv", usecols=columns)[columns].to_numpy()
        x = table[:, :mc.STATE_DIM]
        runs[name] = {"x": x, "variance": table[:, mc.STATE_DIM:mc.STATE_DIM + mc.ERROR_DIM],
                      "cross": table[:, -1], "error": mc.error_state(truth, x)}
    return truth, runs


def save_compact_run(data, path):
    """The columns the figures need from the csv files of one run, in single precision, so a
    run can be carried around without its gigabytes of csv."""
    truth, runs = read_run(data, NAMES)
    arrays = {"truth": truth.astype(np.float32)}
    for name, run in runs.items():
        for key in ("x", "variance", "cross"):
            arrays[f"{name}_{key}"] = run[key].astype(np.float32)
    np.savez_compressed(path, **arrays)


def ellipse(center, var_n, var_e, cross, color, linewidth):
    """95% ellipse of the horizontal position, drawn east to the right and north up"""
    covariance = np.array([[var_e, cross], [cross, var_n]])
    values, vectors = np.linalg.eigh(covariance)
    scale = np.sqrt(chi2.ppf(0.95, 2) * values)
    angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
    return Ellipse(center, 2 * scale[1], 2 * scale[0], angle=angle, fill=False,
                   edgecolor=color, linewidth=linewidth, zorder=4)


def path_plan_figure(t, truth, runs, denied):
    """Top row the whole path from above per family, bottom row a zoom on the moment the
    extended filter is furthest off, with every estimate and its 95% ellipse there."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.9), layout="constrained")
    inside = (t >= denied[0]) & (t < denied[1])
    horizontal = np.linalg.norm(runs["EKF"]["error"][:, :2], axis=1)
    k = np.flatnonzero(inside)[np.argmax(horizontal[inside])]
    window = np.abs(t - t[k]) <= 8.0
    sigma = max(np.sqrt(runs[n]["variance"][k, :2].max()) for _, n, _ in FAMILIES)
    half = max(1.2 * horizontal[k], 3.0 * sigma, 0.5)
    center = truth[k, 1], truth[k, 0]
    for col, (family, f, s) in enumerate(FAMILIES):
        top, zoom = axes[0, col], axes[1, col]
        top.plot(truth[:, 1], truth[:, 0], color=TRUTH, linewidth=1.4, zorder=2)
        for name in (f, s):
            x = runs[name]["x"]
            top.plot(x[:, 1], x[:, 0], color=COLORS[name], linewidth=0.5 + 0.4 * width(name),
                     zorder=3)
        top.add_patch(Rectangle((center[0] - half, center[1] - half), 2 * half, 2 * half,
                                fill=False, edgecolor=TRUTH, linewidth=0.7, zorder=4))
        top.set_aspect("equal", adjustable="datalim")
        top.set_title(family, loc="left", fontweight="bold")
        top.set_xlabel("east [m]")
        tidy(top)

        zoom.plot(truth[window, 1], truth[window, 0], color=TRUTH, linewidth=1.4, zorder=2)
        zoom.plot(*center, "o", color=TRUTH, markersize=4, zorder=5)
        for name in (f, s):
            run = runs[name]
            zoom.plot(run["x"][window, 1], run["x"][window, 0], color=COLORS[name],
                      linewidth=width(name), zorder=3)
            zoom.plot(run["x"][k, 1], run["x"][k, 0], "o", color=COLORS[name], markersize=4,
                      markeredgecolor="white", markeredgewidth=0.5, zorder=5)
            zoom.add_patch(ellipse((run["x"][k, 1], run["x"][k, 0]), run["variance"][k, 0],
                                   run["variance"][k, 1], run["cross"][k], COLORS[name],
                                   width(name) - 0.2))
        zoom.set_xlim(center[0] - half, center[0] + half)
        zoom.set_ylim(center[1] - half, center[1] + half)
        zoom.set_aspect("equal")
        zoom.set_xlabel("east [m]")
        zoom.set_title(f"zoom, {t[k]:.0f} s ± 8 s, 95% ellipses", loc="left",
                       fontsize=FONT - 1.5)
        tidy(zoom)
    axes[0, 0].set_ylabel("north [m]")
    axes[1, 0].set_ylabel("north [m]")
    legend(figure, NAMES, [Line2D([], [], color=TRUTH, linewidth=1.4, label="truth")], ncol=7)
    return figure


def errors_figure(t, runs, family, denied):
    """Error per axis with the reported 95% band, the report's single-run layout: position
    on the left, attitude about the body axes on the right."""
    _, f, s = next(fam for fam in FAMILIES if fam[0] == family)
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH, 5.4), sharex=True, layout="constrained")
    labels = (("north [m]", 0, 1.0), ("east [m]", 1, 1.0), ("down [m]", 2, 1.0),
              ("roll [deg]", 6, np.degrees(1.0)), ("pitch [deg]", 7, np.degrees(1.0)),
              ("yaw [deg]", 8, np.degrees(1.0)))
    span = {"denied": denied, "timesteps": len(t), "dt": t[1] - t[0]}
    block = max(1, len(t) // 3000)
    tt = t[::block]
    for i, (label, index, scale) in enumerate(labels):
        axis = axes[i % 3, i // 3]
        style_time(axis, span, label_denied=i in (0, 3))
        axis.axhline(0, color=TRUTH, linewidth=0.5, zorder=1)
        extreme = 0.0
        for name in (f, s):
            error = runs[name]["error"][::block, index] * scale
            band = 1.96 * np.sqrt(runs[name]["variance"][::block, index]) * scale
            axis.fill_between(tt, -band, band, color=COLORS[name], alpha=0.18, linewidth=0,
                              zorder=2)
            axis.plot(tt, error, color=COLORS[name], linewidth=width(name) - 0.3, zorder=3)
            settled = tt > tt[-1] * 0.03
            extreme = max(extreme, np.abs(error[settled]).max(), band[settled].max())
        axis.set_ylim(-1.15 * extreme, 1.15 * extreme)
        axis.set_ylabel(label)
        tidy(axis)
    for axis in axes[2]:
        axis.set_xlabel("time [s]")
    axes[0, 0].set_xlim(t[0], t[-1])
    axes[0, 0].set_title("Position error", loc="left", fontweight="bold", pad=12)
    axes[0, 1].set_title("Attitude error, body axes", loc="left", fontweight="bold", pad=12)
    legend(figure, (f, s), [matplotlib.patches.Patch(color=MUTED, alpha=0.35, linewidth=0,
                                                     label="reported 95% band")])
    return figure


def biases_figure(t, truth, runs, names):
    """True bias and its estimates, accelerometer above and gyro below."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 3.9), sharex=True, layout="constrained")
    rows = (("accel. bias [mg]", slice(10, 13), 1e3 / 9.81),
            ("gyro bias [deg/h]", slice(13, 16), np.degrees(1.0) * 3600))
    block = max(1, len(t) // 3000)
    for row, (label, state, scale) in enumerate(rows):
        for col, axis_name in enumerate(("x", "y", "z")):
            axis = axes[row, col]
            index = state.start + col
            for name in names:
                axis.plot(t[::block], runs[name]["x"][::block, index] * scale, color=COLORS[name],
                          linewidth=width(name) - 0.2, zorder=3)
            axis.plot(t[::block], truth[::block, index] * scale, color=TRUTH, linewidth=1.2,
                      linestyle=DASHED, zorder=4)
            axis.set_title(f"{axis_name}", loc="left", fontsize=FONT, pad=3)
            tidy(axis)
            if row == 1:
                axis.set_xlabel("time [s]")
        axes[row, 0].set_ylabel(label)
    axes[0, 0].set_xlim(t[0], t[-1])
    legend(figure, names, [Line2D([], [], color=TRUTH, linewidth=1.2, linestyle=DASHED,
                                  label="truth")])
    return figure


# --- main -------------------------------------------------------------------------------------

def save(figure, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path)
    plt.close(figure)
    print(f"  {path}", flush=True)


def single_run(case_dir, summary, out):
    data = case_dir / "data"
    if not (data / "truth.csv").exists() and not (data / COMPACT_RUN).exists():
        print(f"  no single run in {data}, skipping its figures")
        return
    truth, runs = read_run(data, NAMES)
    t = np.arange(len(truth)) * summary["dt"]
    denied = summary["denied"]
    save(path_plan_figure(t, truth, runs, denied), out / "path_plan.pdf")
    paths = {n: runs[n]["x"][:, :3] for n in NAMES}
    save(paths_figure(truth[:, :3], paths, (("EKF", "IEKF"), ("ERTS", "IEKS"))),
         out / "paths_3d.pdf")
    for family, _, _ in FAMILIES:
        save(errors_figure(t, runs, family, denied), out / f"errors_{family.lower()}.pdf")
    save(biases_figure(t, truth, runs, ("EKF", "ERTS")), out / "biases.pdf")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, default=Path.home() / "Desktop/Proposed_Figures/views")
    parser.add_argument("cases", type=Path, nargs=3, help="poor, calibrated and realistic case dirs")
    parser.add_argument("--skip-single", action="store_true", help="only the Monte Carlo figures")
    args = parser.parse_args()
    summaries = [load(c) for c in args.cases]

    tex = phases_table(summaries)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "phases_table.tex").write_text(tex)
    compile_table(tex, args.out / "phases_table.pdf")
    save(phases_figure(summaries), args.out / "phases.pdf")
    save(smoother_gain_figure(summaries), args.out / "smoother_gain.pdf")
    save(anis_figure(summaries), args.out / "anis.pdf")
    save(bias_learning_figure(summaries), args.out / "bias_learning.pdf")
    for case_dir, summary in zip(args.cases, summaries):
        out = args.out / case_dir.parents[1].name
        families = ("Extended", "Iterated") if case_dir.parents[1].name.startswith(
            ("poor", "exaggerated")) else ("Extended",)
        for family in families:
            save(axes_figure(summary, family), out / f"axes_{family.lower()}.pdf")
        if not args.skip_single:
            single_run(case_dir, summary, out)


if __name__ == "__main__":
    main()
