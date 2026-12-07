#!/usr/bin/env python3
"""The 3-D INS estimators compared in pairs, extended against unscented, unscented against
iterated, and then all three, from the summary.npy files of monte_carlo_ins_3d.py.

usage: plot_ins3d_pairs.py [--out DIR] poor_case calibrated_case realistic_case

The figures use the poor initialization, the only case where the estimators differ; the
table holds all three cases.

    1_ekf_vs_ukf.pdf         over time: yaw RMSE, position RMSE and the position RMSE over the
                             reported spread, filters left and smoothers right, two curves a panel
    2_ekf_vs_ukf_runs.pdf    run by run, the UKF against the EKF of the same run, and the URTSS
                             against the ERTS
    3_ukf_vs_iekf.pdf        as 1, the unscented against the iterated
    4_ukf_vs_iekf_runs.pdf   as 2, the unscented against the iterated
    5_all_three.pdf          as 1, all three
    6_all_three_runs.pdf     the spread over the runs of each estimator, a box per estimator
    7_pairs_table.tex/.pdf   every pair in every case: median change over the runs, the runs
                             won and the Wilcoxon signed-rank p-value

The time panels of the three time figures share their scales, so they can be laid side by side.
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.ticker import FixedLocator
from scipy.stats import wilcoxon

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plot_ins3d_method_comparison import (COLORS, DASHED, FONT, LEGEND, MUTED, TRUTH,  # noqa: E402
                                          WIDTH, compile_table, style_time, time_axis)
from plot_ins3d_monte_carlo import auto_log_axis, load, log_ticks, thin, width  # noqa: E402

FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
SMOOTHER_OF = dict(zip(FILTERS, SMOOTHERS))
CASE_TITLES = ("Poor initialization", "Calibrated", "Realistic 30 min dive")
RUN_METRICS = (("position RMSE [m]", "rmse"), ("attitude RMSE [deg]", "attitude_rmse"),
               ("position ANEES", "anees_position"))


def tidy(axis):
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.spines[["top", "right"]].set_visible(False)


def curves(summary, name):
    """yaw RMSE, position RMSE and position RMSE over the reported spread, thinned"""
    t = time_axis(summary)
    tt, yaw = thin(t, np.degrees(summary[name]["component_rmse_t"][:, 8]), squared=True)
    _, rmse = thin(t, summary[name]["rmse_t"], squared=True)
    _, sigma = thin(t, summary[name]["sigma_t"], squared=True)
    return tt, (yaw, rmse, rmse / sigma)


def time_limits(summary):
    """One log scale per row over all six estimators, the same in every time figure."""
    rows = list(zip(*(curves(summary, n)[1] for n in FILTERS + SMOOTHERS)))
    rows[2] = rows[2] + (np.array([0.8]),)
    limits = []
    for row in rows:
        values = np.concatenate([v[np.isfinite(v) & (v > 0)] for v in row])
        limits.append((np.percentile(values, 0.5) / 1.3, values.max() * 1.3))
    return limits


def set_log(axis, low, high):
    axis.set_yscale("log")
    axis.set_ylim(low, high)
    axis.yaxis.set_major_locator(FixedLocator(log_ticks(low, high)))
    axis.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g"))
    axis.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())


def time_figure(summary, filters, limits):
    """Filters in the left column, their smoothers in the right, the same rows in both."""
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH, 5.4), sharex=True, sharey="row",
                                layout="constrained")
    for col, names in enumerate((filters, tuple(SMOOTHER_OF[f] for f in filters))):
        for name in names:
            tt, rows = curves(summary, name)
            for row, v in enumerate(rows):
                axes[row, col].plot(tt, v, color=COLORS[name], linewidth=width(name) + 0.2,
                                    zorder=3)
        for row in range(3):
            style_time(axes[row, col], summary, label_denied=row == 0)
        axes[0, col].set_title("Filters" if col == 0 else "Smoothers", loc="left",
                               fontweight="bold", pad=12)
        axes[0, col].legend(handles=[Line2D([], [], color=COLORS[n], linewidth=width(n) + 0.6,
                                            label=n) for n in names],
                            loc="upper right", ncol=len(names),
                            **{**LEGEND, "handlelength": 1.4, "columnspacing": 1.0})
        axes[2, col].axhline(1.0, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=2)
        axes[2, col].set_xlabel("time [s]")
    for row, (low, high) in enumerate(limits):
        set_log(axes[row, 0], low, high)
    axes[0, 0].set_ylabel("yaw RMSE [deg]")
    axes[1, 0].set_ylabel("position RMSE [m]")
    axes[2, 0].set_ylabel("position RMSE /\nreported spread")
    axes[2, 0].annotate("RMSE = reported", (np.mean(summary["denied"]), 1.0), xytext=(0, -3),
                        textcoords="offset points", ha="center", va="top",
                        fontsize=FONT - 1.5, color=TRUTH)
    axes[0, 0].set_xlim(0, time_axis(summary)[-1])
    return figure


def runs_figure(summary, base, other):
    """One point per run, the base estimator on x, the other on y; below the diagonal the
    other one did better in that run. Filters in the top row, smoothers below."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.5), layout="constrained")
    for row, (b, o) in enumerate(((base, other), (SMOOTHER_OF[base], SMOOTHER_OF[other]))):
        for col, (label, key) in enumerate(RUN_METRICS):
            axis = axes[row, col]
            x = np.asarray(summary[b][key], float)
            y = np.asarray(summary[o][key], float)
            axis.scatter(x, y, s=10, color=COLORS[o], edgecolor="white", linewidth=0.3, zorder=3)
            auto_log_axis(axis, [x, y])
            low, high = axis.get_ylim()
            axis.set_xlim(low, high)
            if key == "anees_position":
                ticks = [v for v in (3, 10, 30, 100, 300) if low <= v <= high]
                axis.yaxis.set_major_locator(FixedLocator(ticks))
                axis.axhline(3, color=MUTED, linewidth=0.6, zorder=1)
                axis.axvline(3, color=MUTED, linewidth=0.6, zorder=1)
            axis.set_xscale("log")
            axis.xaxis.set_major_locator(axis.yaxis.get_major_locator())
            axis.xaxis.set_major_formatter(axis.yaxis.get_major_formatter())
            axis.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
            axis.plot([low, high], [low, high], color=TRUTH, linewidth=0.7, linestyle=DASHED,
                      zorder=2)
            axis.set_aspect("equal", adjustable="box")
            tidy(axis)
            axis.set_title(f"{o} better in {np.sum(y < x)}/{len(x)} runs", fontsize=FONT - 1,
                           pad=4)
            axis.set_xlabel(f"{b}, {label}", fontsize=FONT - 0.5)
            axis.set_ylabel(o if col == 0 else None)
    return figure


def boxes_figure(summary):
    """The spread over the runs, a box per estimator: median, quartiles and 5 to 95%."""
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.2), layout="constrained")
    for row, names in enumerate((FILTERS, SMOOTHERS)):
        for col, (label, key) in enumerate(RUN_METRICS):
            axis = axes[row, col]
            data = [np.asarray(summary[n][key], float) for n in names]
            parts = axis.boxplot(data, whis=(5, 95), widths=0.55, patch_artist=True,
                                 showfliers=False, medianprops=dict(color=TRUTH, linewidth=1.2))
            for patch, name in zip(parts["boxes"], names):
                patch.set(facecolor=COLORS[name], edgecolor=COLORS[name], alpha=0.85)
            for whisker in parts["whiskers"] + parts["caps"]:
                whisker.set(color=MUTED, linewidth=0.8)
            # the runs beyond the 95% whisker are drawn on their own
            for i, (name, d) in enumerate(zip(names, data), start=1):
                tail = d[d > np.percentile(d, 95)]
                axis.scatter(np.full(len(tail), i), tail, s=8, color=COLORS[name], zorder=3)
            auto_log_axis(axis, data)
            if key == "anees_position":
                axis.axhline(3, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=1)
                low, high = axis.get_ylim()
                axis.yaxis.set_major_locator(FixedLocator(
                    [v for v in (1, 3, 10, 30, 100, 300) if low <= v <= high]))
            axis.set_xticks([1, 2, 3], names)
            axis.grid(axis="y", color=MUTED, alpha=0.25, linewidth=0.5)
            axis.spines[["top", "right"]].set_visible(False)
            if row == 0:
                axis.set_title(label, loc="left", fontsize=FONT)
    return figure


# --- the table --------------------------------------------------------------------------------

PAIRS = (("EKF", "UKF"), ("ERTS", "URTSS"), ("UKF", "IEKF"), ("URTSS", "IEKS"),
         ("EKF", "IEKF"), ("ERTS", "IEKS"))


def change(summary, base, other, key, places):
    x = np.asarray(summary[base][key], float)
    y = np.asarray(summary[other][key], float)
    median = round(100 * np.median(y / x - 1), places) + 0.0
    p = wilcoxon(x, y).pvalue
    p_text = r"$<$0.001" if p < 0.001 else f"{p:.2f}" if p >= 0.01 else f"{p:.3f}"
    return f"{median:+.{places}f}" if median else f"{0:.{places}f}", f"{np.sum(y < x)}", p_text


def table_tex(summaries):
    lines = [r"\begin{table}[htbp]", r"  \centering", r"  \small",
             r"  \caption[3D INS, the estimators in pairs]{The second estimator of each pair"
             r" against the first, 100 runs, figure-eight. $\Delta$ is the median over the runs"
             r" of the change in percent, wins the runs where the second is lower, $p$ the"
             r" Wilcoxon signed-rank test of the paired runs.}",
             r"  \label{tab:ins3d_pairs}",
             r"  \begin{tabular}{ll rrr rrr rr}", r"    \toprule",
             r"    & & \multicolumn{3}{c}{position RMSE} & \multicolumn{3}{c}{attitude RMSE}"
             r" & \multicolumn{2}{c}{position ANEES} \\",
             r"    \cmidrule(lr){3-5} \cmidrule(lr){6-8} \cmidrule(l){9-10}",
             r"    case & pair & $\Delta$ [\%] & wins & $p$ & $\Delta$ [\%] & wins & $p$"
             r" & $\Delta$ [\%] & wins \\"]
    for summary, title in zip(summaries, CASE_TITLES):
        lines.append(r"    \midrule")
        places = 1 if title.startswith("Poor") else 2
        for i, (base, other) in enumerate(PAIRS):
            rmse = change(summary, base, other, "rmse", places)
            att = change(summary, base, other, "attitude_rmse", places)
            anees = change(summary, base, other, "anees_position", places)
            case = title if i == 0 else ""
            lines.append(f"    {case} & {base} $\\to$ {other} & {' & '.join(rmse)}"
                         f" & {' & '.join(att)} & {anees[0]} & {anees[1]} \\\\")
            if i in (1, 3):
                lines.append(r"    \cmidrule(l){2-10}")
    lines += [r"    \bottomrule", r"  \end{tabular}", r"\end{table}"]
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path,
                        default=Path.home() / "Desktop/Proposed_Figures/comparisons")
    parser.add_argument("cases", type=Path, nargs=3, help="poor, calibrated and realistic case dirs")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    summaries = [load(c) for c in args.cases]
    poor = summaries[0]
    limits = time_limits(poor)

    figures = {"1_ekf_vs_ukf": time_figure(poor, ("EKF", "UKF"), limits),
               "2_ekf_vs_ukf_runs": runs_figure(poor, "EKF", "UKF"),
               "3_ukf_vs_iekf": time_figure(poor, ("UKF", "IEKF"), limits),
               "4_ukf_vs_iekf_runs": runs_figure(poor, "UKF", "IEKF"),
               "5_all_three": time_figure(poor, FILTERS, limits),
               "6_all_three_runs": boxes_figure(poor)}
    for name, figure in figures.items():
        figure.savefig(args.out / f"{name}.pdf")
        plt.close(figure)
    tex = table_tex(summaries)
    (args.out / "7_pairs_table.tex").write_text(tex)
    compile_table(tex, args.out / "7_pairs_table.pdf")
    print(f"wrote {len(figures)} figures and a table to {args.out}")


if __name__ == "__main__":
    main()
