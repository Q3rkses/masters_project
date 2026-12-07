#!/usr/bin/env python3
"""Figures of the 2D INS results section, from the 1279-run Monte Carlo of results/INS2D_1279.

    ins2d_outage_rmse.pdf        position RMSE against the reported spread, EKF and ERTS
    ins2d_outage_nees.pdf        position NEES over time, EKF and ERTS, with the 95 % band
    ins2d_no_gnss_vs_outage.pdf  filter and smoother error with and without the closing fix
    ins2d_mistuned_dvl_nis.pdf   DVL NIS over time, matched and mistuned bias model

usage: plot_ins2d_results.py [--out DIR]
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from scipy.stats import chi2

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plot_ins3d_method_comparison import (COLORS, DASHED, DENIED, FONT, LEGEND,  # noqa: E402
                                          MUTED, TRUTH, WIDTH, style_time, time_axis)

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results/INS2D_1279"
OUTAGE = RESULTS / "ukf/figure_eight_outage"
MISTUNED = RESULTS / "gnss_outage/figure_eight_mistuned"
NO_GNSS = RESULTS / "dead_reckoning/figure_eight"
OUT = Path.home() / "Desktop/regenerate/generated/Figures/results/2D"

MATCHED_COLOR, MISTUNED_COLOR = "#A8242C", "#E8963A"
BAND_FILL, BAND_EDGE = "#C9D3DC", "#7F93A8"
NIS_BIN = 10.0  # s


def load(case):
    return np.load(case / "monte_carlo/summary.npy", allow_pickle=True).item()


def entry(summary, name):
    prefix = "ukf_" if name in ("UKF", "URTSS") else "ekf_"
    return summary[(prefix, name)]


def legend_below(figure, handles, ncol):
    figure.legend(handles=handles, loc="outside lower center", ncol=ncol, **LEGEND)


def band(axis, low, high, x=None):
    if x is None:
        axis.axhspan(low, high, color=BAND_FILL, alpha=0.5, linewidth=0, zorder=1)
        for value in (low, high):
            axis.axhline(value, color=BAND_EDGE, linewidth=0.6, linestyle=DASHED, zorder=1)
    else:
        axis.fill_between(x, low, high, color=BAND_FILL, alpha=0.5, linewidth=0, step="mid",
                          zorder=1)


def outage_rmse_figure(summary):
    t = time_axis(summary)
    figure, axis = plt.subplots(figsize=(WIDTH, 2.6), layout="constrained")
    style_time(axis, summary, label_denied=True)
    for name in ("EKF", "ERTS"):
        e = entry(summary, name)
        axis.plot(t, e["rmse_t"], color=COLORS[name], linewidth=1.3, zorder=3)
        axis.plot(t, e["sigma_t"], color=COLORS[name], linewidth=1.0, linestyle=DASHED,
                  zorder=4)
    axis.set_ylim(0, None)
    axis.set_ylabel("position error [m]")
    axis.set_xlabel("time [s]")
    legend_below(figure, [
        Line2D([], [], color=COLORS["EKF"], linewidth=1.3, label="EKF"),
        Line2D([], [], color=COLORS["ERTS"], linewidth=1.3, label="ERTS"),
        Line2D([], [], color=MUTED, linewidth=1.3, label="RMSE over runs"),
        Line2D([], [], color=MUTED, linewidth=1.0, linestyle=DASHED,
               label=r"reported $\sqrt{\mathrm{tr}\,\mathbf{P}_p}$"),
        Patch(color=DENIED, label="GNSS denied")], ncol=5)
    return figure


def outage_nees_figure(summary):
    t = time_axis(summary)
    M = summary["runs"]
    low, high = chi2.ppf([0.025, 0.975], 2 * M) / M
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.5), sharey=True, layout="constrained")
    for axis, name, title in zip(axes, ("EKF", "ERTS"), ("Filter", "Smoother")):
        style_time(axis, summary, label_denied=True)
        band(axis, low, high)
        axis.plot(t, entry(summary, name)["nees_mean"], color=COLORS[name], linewidth=0.8,
                  zorder=3)
        axis.set_title(title, loc="left", fontweight="bold")
        axis.set_xlabel("time [s]")
    axes[0].set_ylabel("position NEES")
    axes[0].set_ylim(1.75, 2.3)
    legend_below(figure, [
        Line2D([], [], color=COLORS["EKF"], linewidth=1.2, label="EKF"),
        Line2D([], [], color=COLORS["ERTS"], linewidth=1.2, label="ERTS"),
        Patch(facecolor=BAND_FILL, edgecolor=BAND_EDGE, linestyle=DASHED,
              label=f"95 % band, {M} runs"),
        Patch(color=DENIED, label="GNSS denied")], ncol=4)
    return figure


def no_gnss_figure(outage, no_gnss):
    t = time_axis(outage)
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.5), sharey=True, layout="constrained")
    for axis, summary, title in zip(axes, (outage, no_gnss),
                                    ("GNSS denied 45–255 s", "No GNSS")):
        axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
        axis.set_axisbelow(True)
        axis.spines[["top", "right"]].set_visible(False)
        axis.set_xlim(0, t[-1])
        if title.startswith("GNSS denied"):
            axis.axvspan(*summary["denied"], color=DENIED, linewidth=0, zorder=0)
        for name in ("EKF", "ERTS"):
            axis.plot(t, entry(summary, name)["rmse_t"], color=COLORS[name], linewidth=1.3,
                      zorder=3)
        axis.set_title(title, loc="left", fontweight="bold")
        axis.set_xlabel("time [s]")
    axes[1].text(0.97, 0.05, "EKF and ERTS coincide", color=MUTED, fontsize=FONT - 1,
                 ha="right", va="bottom", transform=axes[1].transAxes)
    axes[0].set_ylim(0, None)
    axes[0].set_ylabel("position RMSE [m]")
    legend_below(figure, [
        Line2D([], [], color=COLORS["EKF"], linewidth=1.3, label="EKF"),
        Line2D([], [], color=COLORS["ERTS"], linewidth=1.3, label="ERTS"),
        Patch(color=DENIED, label="GNSS denied")], ncol=3)
    return figure


def binned_nis(summary, sensor):
    nis = summary["nis"][("ekf_", sensor)]
    times = nis["steps"] * summary["dt"]
    edges = np.arange(0, summary["timesteps"] * summary["dt"] + NIS_BIN, NIS_BIN)
    which = np.clip(np.digitize(times, edges) - 1, 0, len(edges) - 2)
    counts = np.bincount(which, minlength=len(edges) - 1)
    sums = np.bincount(which, weights=nis["values"], minlength=len(edges) - 1)
    centers = (edges[:-1] + edges[1:]) / 2
    return centers, sums / np.maximum(counts, 1), counts


def mistuned_nis_figure(matched, mistuned):
    figure, axis = plt.subplots(figsize=(WIDTH, 2.4), layout="constrained")
    style_time(axis, matched, label_denied=True)
    centers, mean, counts = binned_nis(matched, "DVL")
    low, high = chi2.ppf(0.025, 2 * counts) / counts, chi2.ppf(0.975, 2 * counts) / counts
    band(axis, low, high, x=centers)
    axis.axhline(2, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=2)
    for summary, color in ((matched, MATCHED_COLOR), (mistuned, MISTUNED_COLOR)):
        centers, mean, _ = binned_nis(summary, "DVL")
        axis.plot(centers, mean, color=color, linewidth=1.3, drawstyle="steps-mid", zorder=3)
    axis.set_ylim(1.8, 2.1)
    axis.set_ylabel("DVL NIS")
    axis.set_xlabel("time [s]")
    legend_below(figure, [
        Line2D([], [], color=MATCHED_COLOR, linewidth=1.3, label="matched model"),
        Line2D([], [], color=MISTUNED_COLOR, linewidth=1.3, label="mismatched model"),
        Patch(facecolor=BAND_FILL, label=f"95 % band, {matched['runs']} runs"),
        Patch(color=DENIED, label="GNSS denied")], ncol=2)
    return figure


def main():
    out = OUT
    if "--out" in sys.argv:
        out = Path(sys.argv[sys.argv.index("--out") + 1])
    out.mkdir(parents=True, exist_ok=True)
    outage, mistuned, no_gnss = load(OUTAGE), load(MISTUNED), load(NO_GNSS)
    figures = {"ins2d_outage_rmse.pdf": outage_rmse_figure(outage),
               "ins2d_outage_nees.pdf": outage_nees_figure(outage),
               "ins2d_no_gnss_vs_outage.pdf": no_gnss_figure(outage, no_gnss),
               "ins2d_mistuned_dvl_nis.pdf": mistuned_nis_figure(outage, mistuned)}
    for name, figure in figures.items():
        figure.savefig(out / name)
        plt.close(figure)
        print(out / name)


if __name__ == "__main__":
    main()
