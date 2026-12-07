#!/usr/bin/env python3
"""Extended, unscented and iterated estimators compared on the 3-D exaggerated poor
initialization, figure-eight.

usage: plot_ins3d_method_comparison.py [single_run_data] [monte_carlo_summary] [out_dir]

The filter starts with an attitude error of 89 deg (86 deg of it in yaw) and the
magnetometer fires only every 30 to 60 s. The 3-D figures show one run, the tables and
the overview the Monte Carlo of monte_carlo_ins_3d.py. Written to out_dir:

    1_extended_vs_unscented_3d.pdf       EKF and UKF, ERTS and URTSS against the truth in 3-D
    1_extended_vs_unscented_table.tex/.pdf
    2_unscented_vs_iterated_3d.pdf       UKF and IEKF, URTSS and IEKS against the truth in 3-D
    2_unscented_vs_iterated_table.tex/.pdf
    3_all_methods.pdf                    position RMSE, attitude RMSE and consistency of all six
    3_all_methods_table.tex/.pdf
    4_unscented_vs_iterated_over_time.pdf   attitude and position RMSE of UKF and IEKF, and who is ahead when
    4_unscented_vs_iterated_per_run.pdf     per run, UKF minus IEKF in attitude against position
    4_unscented_vs_iterated_phases_table.tex/.pdf   RMSE in the three phases of the run
    5_attitude_axes.pdf                     attitude RMSE about the roll, pitch and yaw axes
    5_yaw_vs_reported.pdf                   yaw RMSE against the reported yaw standard deviation
    5_attitude_table.tex/.pdf

The .tex files are booktabs tables to \\input in the thesis, the .pdf next to them is the
same table compiled on its own for a quick look.
"""

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mpl_toolkits
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator, FormatStrFormatter, FuncFormatter, NullFormatter

# an older system-wide mpl_toolkits can shadow the one that ships with the installed
# matplotlib, so the 3-D axes are taken from next to matplotlib itself
mpl_toolkits.__path__ = [str(Path(matplotlib.__file__).parent.parent / "mpl_toolkits")]
from matplotlib.projections import register_projection  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402

register_projection(Axes3D)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CASE = ROOT / "results/INS3D/exaggerated_poor_initialization/comparison/figure_eight"
SINGLE_RUN = CASE / "data"
SUMMARY = CASE / "monte_carlo/summary.npy"
OUT_DIR = ROOT.parent / "docs/possible_results/3d_ins"

COLORS = {"EKF": "#D8683F", "UKF": "#2A9D8F", "IEKF": "#8E5BB5",
          "ERTS": "#9C2F55", "URTSS": "#3D5A99", "IEKS": "#5E8C31"}
PREFIX = {"EKF": ("ekf_", "updated"), "ERTS": ("ekf_", "smoothed"),
          "UKF": ("ukf_", "updated"), "URTSS": ("ukf_", "smoothed"),
          "IEKF": ("ieks_", "updated"), "IEKS": ("ieks_", "smoothed")}
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
TRUTH = "#2B2B2B"
MUTED = "#8A8984"

WIDTH = 6.1  # inches, the 155 mm text width of the report
FONT = 9
plt.rcParams.update({
    "font.size": FONT, "axes.titlesize": FONT + 0.5, "axes.labelsize": FONT,
    "xtick.labelsize": FONT - 0.5, "ytick.labelsize": FONT - 0.5, "legend.fontsize": FONT,
    "axes.linewidth": 0.6, "pdf.fonttype": 42,
})
LEGEND = dict(frameon=False, handlelength=2.0, columnspacing=1.6)


# --- 3-D paths, one run ----------------------------------------------------------------

def load_single_run(data, names):
    _, truth = mc.read_table(data / "truth.csv")
    x_true = truth[:, 1:mc.STATE_DIM + 1]
    paths = {}
    for name in names:
        prefix, kind = PREFIX[name]
        file = "filter" if kind == "updated" else "smoother"
        x, _ = mc.estimate(data / f"{prefix}{file}.csv", kind)
        paths[name] = x[:, :3]
    return x_true[:, :3], paths


def draw_path(axis, p, color, linewidth):
    """A path in north-east-down, drawn with east to the right, north into the page and
    depth downwards."""
    axis.plot(p[:, 1], p[:, 0], -p[:, 2], color=color, linewidth=linewidth, zorder=3)


def style_3d(axis, limits, depth_label=True):
    axis.set_xlim(limits["east"])
    axis.set_ylim(limits["north"])
    axis.set_zlim(limits["up"])
    # an even grid, every 20 m horizontally and every 4 m in depth
    axis.set_xticks(np.arange(-40, 41, 20))
    axis.set_yticks(np.arange(-40, 41, 20))
    axis.set_zticks(np.arange(0, -17, -4))
    every_40 = FuncFormatter(lambda v, _: f"{v:g}" if round(v) % 40 == 0 else "")
    axis.xaxis.set_major_formatter(every_40)
    axis.yaxis.set_major_formatter(every_40)
    axis.zaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{-v + 0.0:g}"))
    axis.set_xlabel("east [m]", labelpad=-3)
    axis.set_ylabel("north [m]", labelpad=-3)
    axis.set_zlabel("depth [m]" if depth_label else "", labelpad=-5)
    axis.tick_params(pad=-1.5, labelsize=FONT - 1)
    axis.view_init(elev=22, azim=-58)
    axis.set_box_aspect((np.ptp(limits["east"]), np.ptp(limits["north"]), 2.6 * np.ptp(limits["up"])),
                        zoom=1.0)
    axis.patch.set_alpha(0)  # the neighbouring panel's labels stay visible
    for pane in (axis.xaxis.pane, axis.yaxis.pane, axis.zaxis.pane):
        pane.set_facecolor("#F6F4EF")
        pane.set_edgecolor("#D9D6CF")
        pane.set_linewidth(0.6)
    for a in (axis.xaxis, axis.yaxis, axis.zaxis):
        a._axinfo["grid"].update(color="#DEDAD2", linewidth=0.5, linestyle="-")


def paths_figure(x_true, paths, grid):
    """grid holds two rows of two names, filters on top and smoothers below."""
    points = np.vstack([x_true] + [paths[n] for row in grid for n in row])
    low, high = points.min(axis=0), points.max(axis=0)
    limits = {"north": (low[0] - 3, high[0] + 3), "east": (low[1] - 3, high[1] + 3),
              "up": (-high[2] - 1, 1.0)}

    figure = plt.figure(figsize=(WIDTH, 6.0))
    height = 0.95 / 2
    for row, names in enumerate(grid):
        for col, name in enumerate(names):
            # the depth axis is drawn on the right, so only the right column labels it
            axis = figure.add_axes([0.46 * col - 0.03, 0.95 - (row + 1) * height, 0.54, height],
                                   projection="3d")
            draw_path(axis, x_true, TRUTH, 1.7)
            draw_path(axis, paths[name], COLORS[name], 1.1)
            axis.scatter(x_true[0, 1], x_true[0, 0], 0, s=16, color=TRUTH, depthshade=False, zorder=4)
            style_3d(axis, limits, depth_label=col == 1)
            axis.text2D(0.05, 0.93, name, transform=axis.transAxes, fontsize=FONT + 1.5,
                        fontweight="bold", color=TRUTH)
    names = [n for row in grid for n in row]
    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.7, label="truth")] +
                  [Line2D([], [], color=COLORS[n], linewidth=1.6, label=n) for n in names],
                  loc="upper center", ncol=5, columnspacing=1.4, handlelength=1.8, frameon=False)
    return figure


# --- tables -------------------------------------------------------------------------------

# column: (header, unit, per-run key, expected value or None)
COLUMNS = (("RMSE", "m", "rmse", None), ("MAE", "m", "mae", None),
           ("RMSE", r"$^\circ$", "attitude_rmse", None), ("MAE", r"$^\circ$", "attitude_mae", None),
           ("position", "3", "anees_position", 3), ("attitude", "3", "anees_attitude", 3),
           ("full state", "15", "anees_full", 15))


def best(values, expected):
    """Index of the best value, the smallest error or the ANEES closest to its expected value."""
    values = np.asarray(values)
    if expected is None:
        return int(np.argmin(values))
    return int(np.argmin(np.abs(np.log(values / expected))))


def table_tex(summary, groups, caption, short, label):
    """A booktabs table, mean over the runs, the better value within each group in bold."""
    lines = [r"\begin{table}[htbp]", r"    \centering",
             rf"    \caption[{short}]{{{caption}}}", rf"    \label{{{label}}}",
             r"    \begin{tabular}{l cc cc ccc}", r"        \toprule",
             r"        & \multicolumn{2}{c}{Position error [m]} & \multicolumn{2}{c}{Attitude error [$^\circ$]}"
             r" & \multicolumn{3}{c}{ANEES (expected value)} \\",
             r"        \cmidrule(lr){2-3} \cmidrule(lr){4-5} \cmidrule(lr){6-8}",
             r"        Estimator & RMSE & MAE & RMSE & MAE & position (3) & attitude (3) & full (15) \\"]
    for g, group in enumerate(groups):
        lines.append(r"        \midrule")
        cells = {name: [] for name in group}
        for _, _, key, expected in COLUMNS:
            means = [np.nanmean(summary[name][key]) for name in group]
            winner = best(means, expected)
            for i, name in enumerate(group):
                digits = 1 if (expected is not None and means[i] >= 10) else 2
                text = f"{means[i]:.{digits}f}"
                cells[name].append(rf"\textbf{{{text}}}" if i == winner else text)
        for name in group:
            lines.append(f"        {name:6} & " + " & ".join(cells[name]) + r" \\")
    lines += [r"        \bottomrule", r"    \end{tabular}", r"\end{table}"]
    return "\n".join(lines) + "\n"


def compile_table(tex, path):
    """The table alone on a page, so it can be looked at without the thesis."""
    body = tex.replace(r"\begin{table}[htbp]", "").replace(r"\end{table}", "")
    body = "\n".join(line for line in body.splitlines()
                     if not line.strip().startswith((r"\caption", r"\label", r"\centering")))
    document = (r"\documentclass[border=6pt]{standalone}" "\n" r"\usepackage{booktabs}" "\n"
                r"\begin{document}" "\n" + body + "\n" r"\end{document}" "\n")
    with tempfile.TemporaryDirectory() as scratch:
        source = Path(scratch) / "table.tex"
        source.write_text(document)
        subprocess.run(["pdflatex", "-interaction=nonstopmode", "-halt-on-error", source.name],
                       cwd=scratch, check=True, stdout=subprocess.DEVNULL)
        # a move, not a rename, the scratch folder may be on another file system
        shutil.move(Path(scratch) / "table.pdf", path)


# --- all methods at a glance -----------------------------------------------------------------

def overview_figure(summary):
    """Mean over the runs with its 95% t-interval, one row per estimator, filters above the
    line and smoothers below."""
    names = FILTERS + SMOOTHERS
    rows = np.arange(len(names))[::-1]
    panels = (("position RMSE [m]", lambda n: summary[n]["rmse"], False),
              ("attitude RMSE [deg]", lambda n: summary[n]["attitude_rmse"], False),
              ("position ANEES / 3", lambda n: summary[n]["anees_position"] / 3, True))
    figure, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.8), sharey=True, layout="constrained")
    for axis, (label, values_of, logarithmic) in zip(axes, panels):
        for row, name in zip(rows, names):
            mean, lo, hi = mc.t_interval(np.asarray(values_of(name), float))
            axis.plot([max(lo, 1e-3), hi], [row, row], color=COLORS[name], linewidth=2.4,
                      solid_capstyle="round", alpha=0.55)
            axis.scatter([mean], [row], s=34, color=COLORS[name], zorder=3, edgecolors="white",
                         linewidths=0.8)
        axis.axhline(2.5, color=MUTED, linewidth=0.6)
        axis.set_xlabel(label)
        axis.grid(axis="x", color=MUTED, alpha=0.25, linewidth=0.5)
        axis.set_axisbelow(True)
        axis.spines[["top", "right"]].set_visible(False)
        if logarithmic:
            axis.set_xscale("log")
            axis.axvline(1, color=TRUTH, linewidth=0.8, linestyle=(0, (1.5, 1.5)))
            axis.text(1.06, len(names) - 0.55, "consistent", fontsize=FONT - 1, color=MUTED, va="center")
            axis.set_xlim(0.7, 20)
            axis.xaxis.set_major_locator(FixedLocator([1, 2, 5, 10, 20]))
            axis.xaxis.set_major_formatter(FormatStrFormatter("%g"))
            axis.xaxis.set_minor_formatter(NullFormatter())
        else:
            axis.set_xlim(0, None)
    axes[0].set_yticks(rows, names)
    axes[0].set_ylim(-0.6, len(names) - 0.4)
    return figure



# --- over time, Monte Carlo ------------------------------------------------------------------

DENIED = "#EFEBE3"
DASHED = (0, (4, 2))
PHASES = (("0--45 s", 0.0, 45.0), ("45--255 s", 45.0, 255.0), ("255--300 s", 255.0, 300.0))
ATTITUDE_AXES = ((6, "roll"), (7, "pitch"), (8, "yaw"))


def time_axis(summary):
    return np.arange(summary["timesteps"]) * summary["dt"]


def style_time(axis, summary, label_denied=False):
    denied = summary["denied"]
    axis.axvspan(*denied, color=DENIED, linewidth=0, zorder=0)
    if label_denied:
        axis.text(np.mean(denied), 1.01, "GNSS denied", color=MUTED, ha="center", va="bottom",
                  fontsize=FONT - 0.5, transform=axis.get_xaxis_transform())
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)
    axis.set_xlim(0, time_axis(summary)[-1])


def log_axis(axis, ticks, low, high):
    axis.set_yscale("log")
    axis.set_ylim(low, high)
    axis.yaxis.set_major_locator(FixedLocator(ticks))
    axis.yaxis.set_major_formatter(FormatStrFormatter("%g"))
    axis.yaxis.set_minor_formatter(NullFormatter())


def moving_average(values, window):
    padded = np.pad(values, (window // 2, window - 1 - window // 2), mode="edge")
    return np.convolve(padded, np.ones(window) / window, mode="valid")


def handles(names, **kw):
    return [Line2D([], [], color=COLORS[n], linewidth=1.6, label=n, **kw) for n in names]


def unscented_vs_iterated_over_time(summary):
    """Attitude and position RMSE of the UKF and the IEKF over the runs, and underneath how
    much lower or higher the UKF error is than the IEKF error, coloured by who is ahead."""
    t = time_axis(summary)
    window = int(round(2.0 / summary["dt"]))  # 2 s, the filter curves jump at every fix
    figure, axes = plt.subplots(2, 2, figsize=(WIDTH, 4.9), sharex=True, layout="constrained",
                                height_ratios=[1, 0.85])
    columns = (("attitude_rmse_t", "attitude", "RMSE [deg]", ([2, 5, 10, 20, 50], 1.5, 95)),
               ("rmse_t", "position", "RMSE [m]", ([0.2, 0.5, 1, 2, 5, 10, 20], 0.15, 25)))
    for col, (key, title, label, (ticks, low, high)) in enumerate(columns):
        top, bottom = axes[0, col], axes[1, col]
        for name in ("UKF", "IEKF"):
            top.plot(t, summary[name][key], color=COLORS[name], linewidth=1.0)
        log_axis(top, ticks, low, high)
        top.set_ylabel(label)
        top.set_title(title, loc="left")
        style_time(top, summary, label_denied=True)

        ukf = moving_average(summary["UKF"][key], window)
        iekf = moving_average(summary["IEKF"][key], window)
        relative = 100 * (ukf - iekf) / iekf
        bottom.fill_between(t, relative, 0, where=relative <= 0, interpolate=True,
                            color=COLORS["UKF"], alpha=0.75, linewidth=0)
        bottom.fill_between(t, relative, 0, where=relative >= 0, interpolate=True,
                            color=COLORS["IEKF"], alpha=0.75, linewidth=0)
        bottom.axhline(0, color=TRUTH, linewidth=0.7)
        bottom.set_ylim(-70, 50)
        bottom.set_ylabel("UKF error vs IEKF [%]")
        bottom.set_xlabel("time [s]")
        style_time(bottom, summary)
    figure.legend(handles=handles(("UKF", "IEKF")) +
                  [Patch(color=COLORS["UKF"], alpha=0.75, label="UKF error lower"),
                   Patch(color=COLORS["IEKF"], alpha=0.75, label="IEKF error lower")],
                  loc="outside upper center", ncol=4, **LEGEND)
    return figure


def unscented_vs_iterated_per_run(summary):
    """Each run as one point, how much worse the UKF is than the IEKF in attitude and in
    position on the same seed. The four quadrants say who won what."""
    d_att = summary["UKF"]["attitude_rmse"] - summary["IEKF"]["attitude_rmse"]
    d_pos = summary["UKF"]["rmse"] - summary["IEKF"]["rmse"]
    figure, axis = plt.subplots(figsize=(4.6, 3.9), layout="constrained")
    axis.axhline(0, color=MUTED, linewidth=0.8)
    axis.axvline(0, color=MUTED, linewidth=0.8)
    axis.scatter(d_att, d_pos, s=28, color=TRUTH, alpha=0.85, edgecolors="white", linewidths=0.6,
                 zorder=3)
    xr = 1.15 * np.max(np.abs(d_att))
    yr = 1.25 * np.max(np.abs(d_pos))
    axis.set_xlim(-xr, xr)
    axis.set_ylim(-yr, yr)
    axis.fill_between([-xr, 0], -yr, 0, color=COLORS["UKF"], alpha=0.10, linewidth=0, zorder=0)
    axis.fill_between([0, xr], 0, yr, color=COLORS["IEKF"], alpha=0.10, linewidth=0, zorder=0)
    quadrants = ((-1, 1, "UKF better attitude\nIEKF better position", (d_att < 0) & (d_pos > 0)),
                 (1, 1, "IEKF better at both", (d_att > 0) & (d_pos > 0)),
                 (-1, -1, "UKF better at both", (d_att < 0) & (d_pos < 0)),
                 (1, -1, "IEKF better attitude\nUKF better position", (d_att > 0) & (d_pos < 0)))
    for sx, sy, text, mask in quadrants:
        axis.text(sx * 0.96 * xr, sy * 0.95 * yr, f"{text}\n{np.sum(mask)} of {len(d_att)} runs",
                  ha="left" if sx < 0 else "right", va="top" if sy > 0 else "bottom",
                  color=MUTED, fontsize=FONT - 1)
    axis.set_xlabel("attitude RMSE, UKF minus IEKF [deg]")
    axis.set_ylabel("position RMSE, UKF minus IEKF [m]")
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)
    return figure


def attitude_axes_figure(summary):
    """Attitude error about each body axis, filters on the top row and smoothers below.
    Gravity keeps roll and pitch observable, the difficulty is all in the yaw."""
    t = time_axis(summary)
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.4), sharex=True, sharey=True,
                                layout="constrained")
    for row, group in enumerate((FILTERS, SMOOTHERS)):
        for col, (index, label) in enumerate(ATTITUDE_AXES):
            axis = axes[row, col]
            for name in group:
                axis.plot(t, np.degrees(summary[name]["component_rmse_t"][:, index]),
                          color=COLORS[name], linewidth=0.9)
            style_time(axis, summary, label_denied=row == 0)
            if row == 0:
                axis.set_title(label, loc="left")
        axes[row, 0].set_ylabel("RMSE [deg]")
        axes[row, 0].legend(handles=handles(group), loc="upper right", handlelength=1.4,
                            frameon=False)
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    log_axis(axes[0, 0], [0.5, 1, 2, 5, 10, 20, 50], 0.3, 95)
    return figure


def yaw_vs_reported_figure(summary):
    """Yaw RMSE against the yaw standard deviation each estimator reports, one estimator
    per panel. Where the solid curve is above the dashed one the estimator is overconfident."""
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH, 6.0), sharex=True, sharey=True,
                                layout="constrained")
    for row, pair in enumerate(zip(FILTERS, SMOOTHERS)):
        for col, name in enumerate(pair):
            axis = axes[row, col]
            axis.plot(t, np.degrees(summary[name]["component_rmse_t"][:, 8]), color=COLORS[name],
                      linewidth=0.9)
            axis.plot(t, np.degrees(summary[name]["component_sigma_t"][:, 8]), color=COLORS[name],
                      linewidth=1.4, linestyle=DASHED)
            style_time(axis, summary, label_denied=row == 0)
            axis.set_title(name, loc="left")
        axes[row, 0].set_ylabel("yaw [deg]")
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    log_axis(axes[0, 0], [0.5, 1, 2, 5, 10, 20, 50], 0.4, 95)
    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=1.0, label="yaw RMSE over the runs"),
                           Line2D([], [], color=TRUTH, linewidth=1.4, linestyle=DASHED,
                                  label="reported yaw standard deviation")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


# --- phase and attitude tables -----------------------------------------------------------

def phase_rmse(series, t, start, end):
    """RMSE over the runs and over the timesteps of one phase."""
    inside = (t >= start) & (t < end) if end < t[-1] else (t >= start)
    return float(np.sqrt(np.mean(series[inside] ** 2)))


def rows_tex(groups, columns):
    """columns: list of (function name -> value, expected or None). Best of each group in bold."""
    lines = []
    for group in groups:
        lines.append(r"        \midrule")
        cells = {name: [] for name in group}
        for value_of, expected in columns:
            values = [value_of(name) for name in group]
            winner = best(values, expected)
            for i, name in enumerate(group):
                text = f"{values[i]:.2f}" if values[i] < 10 else f"{values[i]:.1f}"
                cells[name].append(rf"\textbf{{{text}}}" if i == winner else text)
        for name in group:
            lines.append(f"        {name:6} & " + " & ".join(cells[name]) + r" \\")
    return lines


def wrap_table(caption, short, label, spec, header, rows):
    return "\n".join([r"\begin{table}[htbp]", r"    \centering",
                      rf"    \caption[{short}]{{{caption}}}", rf"    \label{{{label}}}",
                      rf"    \begin{{tabular}}{{{spec}}}", r"        \toprule"] + header + rows +
                     [r"        \bottomrule", r"    \end{tabular}", r"\end{table}"]) + "\n"


def phases_table(summary):
    t = time_axis(summary)
    columns = [(lambda n, a=a, b=b: phase_rmse(summary[n]["attitude_rmse_t"], t, a, b), None)
               for _, a, b in PHASES]
    columns += [(lambda n, a=a, b=b: phase_rmse(summary[n]["rmse_t"], t, a, b), None)
                for _, a, b in PHASES]
    names = " & ".join(name for name, _, _ in PHASES)
    header = [r"        & \multicolumn{3}{c}{Attitude RMSE [$^\circ$]} & \multicolumn{3}{c}{Position RMSE [m]} \\",
              r"        \cmidrule(lr){2-4} \cmidrule(lr){5-7}",
              rf"        Estimator & {names} & {names} \\"]
    caption = (f"Attitude and position RMSE of the unscented and iterated estimators in the three "
               f"phases of the run, over {summary['runs']} Monte Carlo runs. GNSS is available in "
               "the first and last phase and denied in the middle one. The better value of each "
               "pair is in bold.")
    return wrap_table(caption, "Unscented against iterated by phase, 3D poor initialization",
                      "tab:ins3d_unscented_vs_iterated_phases", "l ccc ccc", header,
                      rows_tex((("UKF", "IEKF"), ("URTSS", "IEKS")), columns))


def attitude_table(summary):
    t = time_axis(summary)
    deg = np.degrees
    columns = [(lambda n, i=i: deg(phase_rmse(summary[n]["component_rmse_t"][:, i], t, 0, t[-1] + 1)), None)
               for i, _ in ATTITUDE_AXES]
    columns += [(lambda n, a=a, b=b: deg(phase_rmse(summary[n]["component_rmse_t"][:, 8], t, a, b)), None)
                for _, a, b in PHASES[:2]]
    columns += [(lambda n: float(np.nanmean(summary[n]["anees_attitude"])), 3)]
    header = [r"        & \multicolumn{3}{c}{RMSE over the run [$^\circ$]} & "
              r"\multicolumn{2}{c}{Yaw RMSE [$^\circ$]} & ANEES \\",
              r"        \cmidrule(lr){2-4} \cmidrule(lr){5-6} \cmidrule(lr){7-7}",
              rf"        Estimator & roll & pitch & yaw & {PHASES[0][0]} & {PHASES[1][0]} & attitude (3) \\"]
    caption = (f"Attitude error about each body axis over {summary['runs']} Monte Carlo runs, "
               "the yaw error in the phase with GNSS and in the outage, and the ANEES of the "
               "attitude. The best filter and the best smoother in each column are in bold, "
               "for the ANEES the one closest to its expected value.")
    return wrap_table(caption, "Attitude accuracy and consistency, 3D poor initialization",
                      "tab:ins3d_attitude", "l ccc cc c", header,
                      rows_tex((FILTERS, SMOOTHERS), columns))


# --- driver ----------------------------------------------------------------------------------

def main():
    data = Path(sys.argv[1]) if len(sys.argv) > 1 else SINGLE_RUN
    summary_path = Path(sys.argv[2]) if len(sys.argv) > 2 else SUMMARY
    out_dir = Path(sys.argv[3]) if len(sys.argv) > 3 else OUT_DIR
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = np.load(summary_path, allow_pickle=True).item()
    runs = summary["runs"]

    x_true, paths = load_single_run(data, FILTERS + SMOOTHERS)
    comparisons = (
        ("1_extended_vs_unscented", (("EKF", "UKF"), ("ERTS", "URTSS")),
         "Extended against unscented estimators, 3D poor initialization",
         "extended and unscented"),
        ("2_unscented_vs_iterated", (("UKF", "IEKF"), ("URTSS", "IEKS")),
         "Unscented against iterated estimators, 3D poor initialization",
         "unscented and iterated"),
    )
    for stem, grid, short, words in comparisons:
        figure = paths_figure(x_true, paths, grid)
        figure.savefig(out_dir / f"{stem}_3d.pdf")
        plt.close(figure)
        caption = (f"Accuracy and consistency of the {words} estimators over {runs} Monte Carlo runs "
                   "of the 3D poor initialization on the figure-eight. Errors and ANEES are means "
                   "over the runs. The better value of each filter pair and each smoother pair is "
                   "in bold, for the ANEES the one closer to its expected value.")
        tex = table_tex(summary, grid, caption, short, f"tab:ins3d_{stem[2:]}")
        (out_dir / f"{stem}_table.tex").write_text(tex)
        compile_table(tex, out_dir / f"{stem}_table.pdf")

    figure = overview_figure(summary)
    figure.savefig(out_dir / "3_all_methods.pdf")
    plt.close(figure)
    caption = (f"Accuracy and consistency of all six estimators over {runs} Monte Carlo runs of the "
               "3D poor initialization on the figure-eight. The best filter and the best smoother "
               "in each column are in bold.")
    tex = table_tex(summary, (FILTERS, SMOOTHERS), caption, "All estimators, 3D poor initialization",
                    "tab:ins3d_all_methods")
    (out_dir / "3_all_methods_table.tex").write_text(tex)
    compile_table(tex, out_dir / "3_all_methods_table.pdf")

    for make, stem in ((unscented_vs_iterated_over_time, "4_unscented_vs_iterated_over_time"),
                       (unscented_vs_iterated_per_run, "4_unscented_vs_iterated_per_run"),
                       (attitude_axes_figure, "5_attitude_axes"),
                       (yaw_vs_reported_figure, "5_yaw_vs_reported")):
        figure = make(summary)
        figure.savefig(out_dir / f"{stem}.pdf")
        plt.close(figure)
    for make, stem in ((phases_table, "4_unscented_vs_iterated_phases_table"),
                       (attitude_table, "5_attitude_table")):
        tex = make(summary)
        (out_dir / f"{stem}.tex").write_text(tex)
        compile_table(tex, out_dir / f"{stem}.pdf")


if __name__ == "__main__":
    main()
