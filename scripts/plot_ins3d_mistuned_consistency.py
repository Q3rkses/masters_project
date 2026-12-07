#!/usr/bin/env python3
"""realistic_mistuned_consistency.pdf: NEES over time in the realistic dive, with the noise the
filters assume tuned to the truth and mistuned (0.93 times the true variance of the IMU, DVL and
magnetometer), over the same 100 seeds.

usage: plot_ins3d_mistuned_consistency.py [--out PATH]

Rows: position, attitude and full-state NEES. Columns: the filters and the smoothers. In this
dive the three families agree to three digits (the attitude error is too small for the
linearization to matter), so each column draws one curve for its three estimators. Tuned and
mistuned have their own colour. Each panel gives the ANEES of both, and the band is the 95%
interval of the NEES averaged over the 100 runs. Curves are averaged in 10 s blocks.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plot_ins3d_method_comparison import DENIED, FONT, LEGEND, MUTED, TRUTH, WIDTH, style_time, time_axis  # noqa: E402
from plot_ins3d_monte_carlo import load, nees_band  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
TUNED = ROOT / "results/INS3D/realistic_long_dive/comparison/figure_eight"
MISTUNED = ROOT / "results/INS3D/realistic_long_dive_overconfident/comparison/figure_eight"
TUNED_COLOR, MISTUNED_COLOR = "#A8242C", "#E8963A"
BAND = "#C9D3DC"
BLOCK = 10.0
PARTS = (("position", 3), ("attitude", 3), ("full", 15))
COLUMNS = (("EKF", "Filters", "EKF, UKF and IEKF coincide"),
           ("ERTS", "Smoothers", "ERTS, URTSS and IEKS coincide"))


def smooth(t, values):
    block = max(1, int(round(BLOCK / (t[1] - t[0]))))
    n = len(t) // block * block
    return t[:n].reshape(-1, block).mean(axis=1), np.nanmean(values[:n].reshape(-1, block), axis=1)


def figure(tuned, mistuned):
    t = time_axis(tuned)
    fig, axes = plt.subplots(3, 2, figsize=(WIDTH, 5.4), sharex=True, layout="constrained")
    for row, (part, dof) in enumerate(PARTS):
        low, high = nees_band(tuned, dof)
        curves = []
        for col, (name, title, note) in enumerate(COLUMNS):
            axis = axes[row, col]
            style_time(axis, tuned)
            axis.axhspan(low, high, color=BAND, alpha=0.55, linewidth=0, zorder=1)
            for edge in (low, high):
                axis.axhline(edge, color="#7F93A8", linewidth=0.6, linestyle=(0, (3, 2)), zorder=1)
            axis.axhline(dof, color=TRUTH, linewidth=0.6, zorder=1)
            means = []
            for s, color in ((tuned, TUNED_COLOR), (mistuned, MISTUNED_COLOR)):
                tt, v = smooth(t, s[name][f"nees_{part}_t"])
                axis.plot(tt, v, color=color, linewidth=1.2, zorder=3)
                curves.append(v)
                means.append(np.mean(s[name][f"anees_{part}"]))
            box = dict(boxstyle="round,pad=0.15", facecolor="white", edgecolor="none", alpha=0.9)
            for line, (mean, color) in enumerate(((means[0], TUNED_COLOR),
                                                  (means[1], MISTUNED_COLOR))):
                axis.text(0.985, 0.13 - 0.1 * line, f"ANEES {mean:.2f}", color=color, ha="right",
                          va="bottom", fontsize=FONT - 2.5, fontweight="bold",
                          transform=axis.transAxes, bbox=box, zorder=6)
            if row == 0:
                axis.set_title(title, loc="left", fontweight="bold", pad=15)
                axis.text(0.0, 1.03, note, color=MUTED, fontsize=FONT - 1.5, va="bottom",
                          transform=axis.transAxes)
            if row == 2:
                axis.set_xlabel("time [s]")
            axis.set_xlim(t[0], t[-1])
        values = np.concatenate(curves)
        span = max(np.percentile(values, 99.5) - dof, dof - np.percentile(values, 0.5), high - dof)
        for axis in axes[row]:
            axis.set_ylim(dof - 1.45 * span, dof + 1.3 * span)
        axes[row, 0].set_ylabel(f"{part} NEES")
    for axis in axes[:, 1]:
        axis.tick_params(labelleft=False)
    entries = [Line2D([], [], color=TUNED_COLOR, linewidth=1.8, label="matched model"),
               Line2D([], [], color=MISTUNED_COLOR, linewidth=1.8,
                      label="mismatched model"),
               Patch(facecolor=BAND, alpha=0.55, edgecolor="#7F93A8", linestyle=(0, (3, 2)),
                     linewidth=0.6, label="95 % band, 100 runs"),
               Patch(color=DENIED, label="GNSS denied")]
    fig.legend(handles=entries, loc="outside upper center", ncol=2,
               **{**LEGEND, "handlelength": 1.8, "columnspacing": 1.6})
    return fig


def main():
    arguments = sys.argv[1:]
    out = Path.home() / "Desktop/regenerate/generated/3D/realistic_mistuned_consistency.pdf"
    if "--out" in arguments:
        out = Path(arguments[arguments.index("--out") + 1])
    f = figure(load(TUNED), load(MISTUNED))
    f.savefig(out)
    print(out)


if __name__ == "__main__":
    main()
