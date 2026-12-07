#!/usr/bin/env python3
"""The 3-D INS results as one story over three cases, from the summary.npy files that
monte_carlo_ins_3d.py writes.

usage: plot_ins3d_story.py [--out DIR] poor_case calibrated_case realistic_case

    1_poor_filters.pdf        poor initialization, the three filters on one axis: yaw RMSE,
                              position RMSE and how far the RMSE is above the reported spread
    2_poor_smoothers.pdf      the same for the three smoothers
    3_poor_paired_runs.pdf    poor initialization, run by run: the unscented and iterated
                              estimator against the extended one of the same run
    4_calibrated.pdf          calibrated case, RMSE against the reported spread for position and
                              yaw, and the position NEES, one column per family
    5_realistic.pdf           the same for the realistic 30 minute dive
    6_difference.pdf          RMSE of the unscented and iterated estimators relative to the
                              extended one over time, one column per case
    7_table.tex/.pdf          the three cases side by side, with the paired comparison

The curves are averaged over the runs and over blocks of time down to about 2000 points.
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402
from plot_ins3d_method_comparison import (COLORS, DASHED, FONT, LEGEND, MUTED, TRUTH,  # noqa: E402
                                          WIDTH, compile_table, style_time, time_axis)
from plot_ins3d_monte_carlo import (FAMILIES, NAMES, WINDOW, auto_log_axis, crop, load,  # noqa: E402
                                    nees_band, thin, width)

CASE_TITLES = ("Poor initialization", "Calibrated", "Realistic 30 min dive")
WINDOW_TITLES = ("Poor initialization", "Calibrated", "Realistic, 0–300 s")
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
BASELINE = {"UKF": "EKF", "IEKF": "EKF", "URTSS": "ERTS", "IEKS": "ERTS"}


def yaw(summary, name, key):
    return np.degrees(summary[name][key][:, 8])


def legend(figure, names, rows=(), markers=False):
    if markers:
        entries = [Line2D([], [], color=COLORS[n], marker="o", linestyle="", markersize=4.5,
                          label=n) for n in names]
    else:
        entries = [Line2D([], [], color=COLORS[n], linewidth=width(n) + 0.4, label=n)
                   for n in names]
    # a single row when it fits, else the estimators above and the line styles below
    columns = len(entries) + len(rows) if len(entries) + len(rows) <= 7 else len(entries)
    figure.legend(handles=entries + list(rows), loc="outside upper center", ncol=columns,
                  **{**LEGEND, "handlelength": 1.6})


def tidy(axis):
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.spines[["top", "right"]].set_visible(False)


# --- poor initialization, one family against the others ---------------------------------------

def convergence_figure(summary, names):
    """Yaw RMSE, position RMSE and the ratio of the position RMSE to the reported spread, the
    three estimators on one axis so their order is read directly."""
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 1, figsize=(WIDTH, 5.4), sharex=True, layout="constrained")
    yaw_curves, position_curves, ratio_curves = [], [], []
    for name in names:
        tt, yaw_rmse = thin(t, yaw(summary, name, "component_rmse_t"), squared=True)
        _, rmse = thin(t, summary[name]["rmse_t"], squared=True)
        _, sigma = thin(t, summary[name]["sigma_t"], squared=True)
        ratio = rmse / sigma
        for axis, v, store in ((axes[0], yaw_rmse, yaw_curves), (axes[1], rmse, position_curves),
                               (axes[2], ratio, ratio_curves)):
            axis.plot(tt, v, color=COLORS[name], linewidth=width(name), zorder=3)
            store.append(v)
    for row, axis in enumerate(axes):
        style_time(axis, summary, label_denied=row == 0)
    auto_log_axis(axes[0], yaw_curves)
    auto_log_axis(axes[1], position_curves)
    auto_log_axis(axes[2], ratio_curves + [np.array([0.8])])
    axes[2].axhline(1.0, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=2)
    axes[2].annotate("RMSE = reported", (np.mean(summary["denied"]), 1.0),
                     xytext=(0, -3), textcoords="offset points", ha="center", va="top",
                     fontsize=FONT - 1.5, color=TRUTH)
    axes[0].set_ylabel("yaw RMSE [deg]")
    axes[1].set_ylabel("position RMSE [m]")
    axes[2].set_ylabel("position RMSE /\n" r"reported $\sqrt{\mathrm{tr}\,P_p}$")
    axes[2].set_xlabel("time [s]")
    axes[2].set_xlim(t[0], t[-1])
    legend(figure, names)
    return figure


def paired_figure(summary):
    """Every run is a point, its extended estimator on x and the unscented or iterated one on
    y. Below the diagonal the alternative did better in that run."""
    panels = (("position RMSE [m]", "rmse"), ("attitude RMSE [deg]", "attitude_rmse"),
              ("position ANEES", "anees_position"))
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.6), layout="constrained")
    for row, (base, others) in enumerate((("EKF", ("UKF", "IEKF")), ("ERTS", ("URTSS", "IEKS")))):
        for col, (label, key) in enumerate(panels):
            axis = axes[row, col]
            x = np.asarray(summary[base][key], float)
            values = [x]
            lines = []
            for name in others:
                y = np.asarray(summary[name][key], float)
                axis.scatter(x, y, s=9, color=COLORS[name], edgecolor="white", linewidth=0.3,
                             zorder=3 if name in ("IEKF", "IEKS") else 2)
                values.append(y)
                lines.append(f"{name} {np.sum(y < x)}/{len(x)}")
            auto_log_axis(axis, values)
            auto_log_axis(axis, values, axis_name="x")
            low, high = axis.get_ylim()
            axis.set_xlim(low, high)
            axis.xaxis.set_major_locator(axis.yaxis.get_major_locator())
            axis.plot([low, high], [low, high], color=TRUTH, linewidth=0.7, linestyle=DASHED,
                      zorder=1)
            if key == "anees_position":
                axis.axhline(3, color=MUTED, linewidth=0.6, zorder=1)
                axis.axvline(3, color=MUTED, linewidth=0.6, zorder=1)
                ticks = FixedLocator([v for v in (3, 10, 30, 100, 300) if low <= v <= high])
                axis.xaxis.set_major_locator(ticks)
                axis.yaxis.set_major_locator(ticks)
            axis.set_aspect("equal", adjustable="box")
            axis.set_title("below the line:\n" + ", ".join(lines), fontsize=FONT - 1.5,
                           color=TRUTH, pad=4)
            tidy(axis)
            axis.set_xlabel(f"{base}, {label}", fontsize=FONT - 0.5)
            if col == 0:
                axis.set_ylabel("UKF / IEKF" if row == 0 else "URTSS / IEKS")
    legend(figure, ("UKF", "IEKF", "URTSS", "IEKS"),
           [Line2D([], [], color=TRUTH, linewidth=0.7, linestyle=DASHED,
                   label="same as EKF / ERTS")], markers=True)
    return figure


# --- a well initialized case, every family ----------------------------------------------------

def case_figure(summary):
    """RMSE against the reported spread for position and yaw, and the position NEES against
    its 95% band for the number of runs, one column per family."""
    t = time_axis(summary)
    figure, axes = plt.subplots(3, 3, figsize=(WIDTH, 5.6), sharex=True, sharey="row",
                                layout="constrained")
    rows = (("position [m]", lambda n, k: summary[n][k], ("rmse_t", "sigma_t")),
            ("yaw [deg]", lambda n, k: yaw(summary, n, k), ("component_rmse_t", "component_sigma_t")))
    for row, (label, get, keys) in enumerate(rows):
        curves = []
        for col, (family, f, s) in enumerate(FAMILIES):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            for name in (f, s):
                for key, style in zip(keys, ("-", DASHED)):
                    tt, v = thin(t, get(name, key), squared=True)
                    axis.plot(tt, v, color=COLORS[name], linestyle=style,
                              linewidth=width(name) - (0.2 if style != "-" else 0))
                    curves.append(v)
            if row == 0:
                axis.set_title(family, loc="left", fontweight="bold", pad=12)
        auto_log_axis(axes[row, 0], curves)
        axes[row, 0].set_ylabel(label)
    low, high = nees_band(summary, 3)
    curves = [np.array([low * 0.8, high * 1.2])]
    for col, (family, f, s) in enumerate(FAMILIES):
        axis = axes[2, col]
        style_time(axis, summary)
        axis.axhspan(low, high, color=MUTED, alpha=0.35, linewidth=0, zorder=1)
        axis.axhline(3, color=TRUTH, linewidth=0.6, zorder=1)
        for name in (f, s):
            tt, v = thin(t, summary[name]["nees_position_t"])
            axis.plot(tt, v, color=COLORS[name], linewidth=width(name), zorder=2)
            curves.append(v)
        axis.set_xlabel("time [s]")
    auto_log_axis(axes[2, 0], curves)
    axes[2, 0].set_ylabel("position NEES")
    axes[0, 0].set_xlim(t[0], t[-1])
    legend(figure, NAMES, [Line2D([], [], color=TRUTH, linewidth=1.0, label="RMSE"),
                           Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED,
                                  label="reported std."),
                           Patch(color=MUTED, alpha=0.35, linewidth=0, label="95% NEES band")])
    return figure


# --- the three cases, relative to the extended estimators -------------------------------------

def difference_figure(summaries):
    """RMSE of each unscented and iterated estimator divided by that of the extended one of
    the same kind, minus one, in percent, over the first WINDOW seconds of every case so the
    long dive is read on the same time axis as the others."""
    summaries = [crop(s, WINDOW) for s in summaries]
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.2), layout="constrained")
    rows = (("position RMSE", lambda s, n: s[n]["rmse_t"]),
            ("yaw RMSE", lambda s, n: yaw(s, n, "component_rmse_t")))
    for col, (summary, title) in enumerate(zip(summaries, WINDOW_TITLES)):
        t = time_axis(summary)
        for row, (label, get) in enumerate(rows):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            axis.axhline(0, color=TRUTH, linewidth=0.7, zorder=2)
            for name, base in BASELINE.items():
                tt, v = thin(t, get(summary, name), squared=True)
                _, b = thin(t, get(summary, base), squared=True)
                relative = 100 * (v / b - 1)
                axis.plot(tt, relative, color=COLORS[name], linewidth=width(name), zorder=3)
            axis.set_xlim(t[0], t[-1])
            # the poor case in tens of percent, the two good cases on one scale so their
            # differences can be compared
            axis.set_ylim(*((-100, 50) if col == 0 else (-3, 3)))
            tidy(axis)
            if row == 1:
                axis.set_xlabel("time [s]")
            if col == 0:
                axis.set_ylabel(f"{label}, % vs\nEKF / ERTS")
        axes[0, col].set_title(title, loc="left", fontweight="bold", pad=12)
    legend(figure, ("UKF", "IEKF", "URTSS", "IEKS"))
    return figure


# --- the table --------------------------------------------------------------------------------

def mean_ci(values, digits):
    mean, low, high = mc.t_interval(np.asarray(values, float))
    return f"{mean:.{digits}f} \\scriptsize$\\pm${(high - low) / 2:.{digits}f}"


def digits_for(value):
    return 2 if value >= 1 else 3


def table_tex(summaries):
    lines = [r"\begin{table}[htbp]", r"  \centering", r"  \small",
             r"  \caption[3D INS, the three cases]{Mean and 95\% interval over 100 runs, figure-eight."
             r" $\Delta$ is the median over the runs of the position RMSE relative to the extended"
             r" estimator of the same run, wins the runs with a lower position RMSE than it.}",
             r"  \label{tab:ins3d_cases}",
             r"  \begin{tabular}{llrrrrr}", r"    \toprule",
             r"    case & & pos.\ RMSE [m] & att.\ RMSE [deg] & pos.\ ANEES & $\Delta$ & wins \\"]
    for summary, title in zip(summaries, CASE_TITLES):
        lines.append(r"    \midrule")
        for i, name in enumerate(FILTERS + SMOOTHERS):
            rmse = np.asarray(summary[name]["rmse"], float)
            att = np.asarray(summary[name]["attitude_rmse"], float)
            if name in BASELINE:
                base = np.asarray(summary[BASELINE[name]]["rmse"], float)
                places = 1 if title.startswith("Poor") else 2
                median = round(100 * np.median(rmse / base - 1), places) + 0.0
                delta = f"{median:+.{places}f}\\,\\%" if median else f"{0:.{places}f}\\,\\%"
                wins = f"{np.sum(rmse < base)}/{len(rmse)}"
            else:
                delta, wins = "--", "--"
            case = title if i == 0 else ""
            lines.append(f"    {case} & {name} & {mean_ci(rmse, digits_for(rmse.mean()))}"
                         f" & {mean_ci(att, digits_for(att.mean()))}"
                         f" & {mean_ci(summary[name]['anees_position'], 2)} & {delta} & {wins} \\\\")
            if i == 2:
                lines.append(r"    \cmidrule(l){2-7}")
    lines += [r"    \bottomrule", r"  \end{tabular}", r"\end{table}"]
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, default=Path.home() / "Desktop/Proposed_Figures/story")
    parser.add_argument("cases", type=Path, nargs=3, help="poor, calibrated and realistic case dirs")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    poor, calibrated, realistic = summaries = [load(c) for c in args.cases]

    figures = {"1_poor_filters": convergence_figure(poor, FILTERS),
               "2_poor_smoothers": convergence_figure(poor, SMOOTHERS),
               "3_poor_paired_runs": paired_figure(poor),
               "4_calibrated": case_figure(calibrated),
               "5_realistic": case_figure(realistic),
               "6_difference": difference_figure(summaries)}
    for name, figure in figures.items():
        figure.savefig(args.out / f"{name}.pdf")
        plt.close(figure)
    tex = table_tex(summaries)
    (args.out / "7_table.tex").write_text(tex)
    compile_table(tex, args.out / "7_table.pdf")
    print(f"wrote {len(figures)} figures and a table to {args.out}")


if __name__ == "__main__":
    main()
