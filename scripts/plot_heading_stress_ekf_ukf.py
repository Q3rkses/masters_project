#!/usr/bin/env python3
"""EKF against UKF when the filter starts from a wrong heading and the magnetometer is sparse.

usage: plot_heading_stress_ekf_ukf.py [single_run_case] [monte_carlo_summary] [out_dir]

The case is the 2-D figure-eight heading-stress run, where the filter believes the
heading is 1.5 rad (86 deg) off the truth and the magnetometer fires only every
30 to 60 s. Four figures are written as PDF, drawn at the size they are printed at:

    ins2d_heading_stress_figure_eight_ekf_erts.pdf     one run, path and heading error, EKF and ERTS
    ins2d_heading_stress_figure_eight_ukf_urtss.pdf    the same run, UKF and URTSS
    ins2d_heading_stress_figure_eight_monte_carlo_rmse.pdf   position RMSE over all runs against sqrt(tr P)
    ins2d_heading_stress_figure_eight_monte_carlo_nees.pdf   position NEES over all runs

The first two share their axis limits so they can be laid side by side. In the
last two the filters are compared in the left panel and the smoothers in the right.

State: [x, y, u, v, psi, b_ax, b_ay, b_gyro].
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.ticker import FormatStrFormatter, LogLocator, NullFormatter
from scipy.stats import chi2

ROOT = Path(__file__).resolve().parents[1]
SINGLE_RUN = ROOT / "results/INS2D/ukf/figure_eight_heading_stress"
MONTE_CARLO = ROOT / "results/INS2D_tau200/ukf/figure_eight_heading_stress/monte_carlo/matched/summary.npy"
OUT_DIR = ROOT.parent / "docs/possible_results/2d_ins"
NAME = "ins2d_heading_stress_figure_eight"

# warm for the linearising pair, cool for the sigma-point pair, checked for colour-blind separation
COLORS = {"EKF": "#D8683F", "ERTS": "#9C2F55", "UKF": "#2A9D8F", "URTSS": "#3D5A99"}
TRUTH = "#2B2B2B"
MUTED = "#8A8984"
DENIED = "#EFEBE3"

WIDTH = 6.1  # inches, the 155 mm text width of the report
FONT = 9
plt.rcParams.update({
    "font.size": FONT,
    "axes.titlesize": FONT,
    "axes.labelsize": FONT,
    "xtick.labelsize": FONT - 0.5,
    "ytick.labelsize": FONT - 0.5,
    "legend.fontsize": FONT,
    "axes.linewidth": 0.6,
    "pdf.fonttype": 42,
})
LEGEND = dict(frameon=False, handlelength=2.0, columnspacing=1.6)

POSITION = slice(0, 2)
HEADING = 4
CONFIDENCE = 0.95
HEADING_WINDOW = 60.0  # s, long enough to see each filter leave the wrong prior


# --- data ----------------------------------------------------------------------

def angle_diff(a, b):
    return np.arctan2(np.sin(a - b), np.cos(a - b))


def read_estimate(path, kind):
    header = path.open().readline().strip().split(",")
    names = [f"x_{kind}_0", f"x_{kind}_1", f"x_{kind}_{HEADING}"]
    return np.loadtxt(path, delimiter=",", skiprows=1, usecols=[header.index(n) for n in names])


def load_single_run(case_dir):
    data = case_dir / "data"
    dt = next(float(line.split(":", 1)[1].split("#")[0])
              for line in (case_dir / "config.yaml").read_text().splitlines()
              if line.startswith("dt:"))
    truth = np.loadtxt(data / "truth.csv", delimiter=",", skiprows=1)[:, 1:]
    t = np.arange(len(truth)) * dt
    estimates = {}
    for prefix, filter_name, smoother_name in (("ekf", "EKF", "ERTS"), ("ukf", "UKF", "URTSS")):
        for kind, name, file in (("updated", filter_name, "filter"),
                                 ("smoothed", smoother_name, "smoother")):
            x = read_estimate(data / f"{prefix}_{file}.csv", kind)
            estimates[name] = {"p": x[:, :2],
                               "heading_error": np.degrees(angle_diff(x[:, 2], truth[:, HEADING]))}
    return t, truth, estimates


# --- styling -------------------------------------------------------------------

def style(axis, denied=None):
    if denied:
        axis.axvspan(*denied, color=DENIED, linewidth=0, zorder=0)
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)


def log_ticks(axis):
    axis.yaxis.set_major_locator(LogLocator(subs=(1.0, 2.0, 5.0)))
    axis.yaxis.set_major_formatter(FormatStrFormatter("%g"))
    axis.yaxis.set_minor_formatter(NullFormatter())


# --- single run, one estimator pair ---------------------------------------------

def single_run_figure(t, truth, estimates, pair, limits):
    """Truth against the filter and against the smoother side by side, and the
    heading error of both underneath."""
    figure = plt.figure(figsize=(WIDTH, 5.4), layout="constrained")
    grid = figure.add_gridspec(2, 2, height_ratios=[1.3, 1])
    paths = [figure.add_subplot(grid[0, 0])]
    paths.append(figure.add_subplot(grid[0, 1], sharex=paths[0], sharey=paths[0]))
    heading = figure.add_subplot(grid[1, :])

    for path, name in zip(paths, pair):
        path.plot(*truth[:, POSITION].T, color=TRUTH, linewidth=2.4, zorder=2)
        path.plot(*estimates[name]["p"].T, color=COLORS[name], linewidth=1.0, zorder=3)
        path.set_aspect("equal")
        path.set_xlabel("x [m]")
        path.set_title(f"truth and {name}", loc="left")
        style(path)
    paths[0].set_xlim(limits["x"])
    paths[0].set_ylim(limits["y"])
    paths[0].set_ylabel("y [m]")
    paths[1].tick_params(labelleft=False)

    within = t <= HEADING_WINDOW
    heading.axhline(0, color=MUTED, linewidth=0.6)
    for name in pair:
        heading.plot(t[within], estimates[name]["heading_error"][within], color=COLORS[name],
                     linewidth=1.1)
    heading.set_xlim(0, HEADING_WINDOW)
    heading.set_ylim(limits["heading"])
    heading.set_xlabel("time [s]")
    heading.set_ylabel("heading error [deg]")
    heading.set_title("heading error", loc="left")
    style(heading)

    figure.legend(handles=[Line2D([], [], color=TRUTH, linewidth=2.4, label="truth")] +
                  [Line2D([], [], color=COLORS[name], linewidth=1.6, label=name) for name in pair],
                  loc="outside upper center", ncol=3, **LEGEND)
    return figure


def shared_limits(truth, estimates):
    points = np.vstack([truth[:, POSITION]] + [e["p"] for e in estimates.values()])
    low, high = points.min(axis=0) - 2, points.max(axis=0) + 2
    errors = np.concatenate([e["heading_error"][1:] for e in estimates.values()])
    return {"x": (low[0], high[0]), "y": (low[1], high[1]),
            "heading": (min(-30, 1.1 * errors.min()), 95)}


# --- Monte Carlo, filters left and smoothers right --------------------------------

DASHED = (0, (4, 2))


def monte_carlo_figure(summary, field, ylabel, band=None):
    """Filters in the left panel and smoothers in the right."""
    dt, denied = summary["dt"], summary["denied"]
    t = np.arange(summary["timesteps"]) * dt
    entry = {key[1]: summary[key] for key in summary["estimators"]}

    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    for axis, pair in zip(axes, (("EKF", "UKF"), ("ERTS", "URTSS"))):
        handles = []
        for name in pair:
            handles += axis.plot(t, entry[name][field], color=COLORS[name], linewidth=1.0, label=name)
        if band is not None:
            for bound in band:
                axis.axhline(bound, color=TRUTH, linewidth=0.8, linestyle=(0, (1.5, 1.5)))
            handles.append(Line2D([], [], color=TRUTH, linewidth=0.8, linestyle=(0, (1.5, 1.5)),
                                  label="95% bounds"))
        style(axis, denied)
        axis.text(np.mean(denied), 1.01, "GNSS denied", color=MUTED, ha="center", va="bottom",
                  fontsize=FONT - 0.5, transform=axis.get_xaxis_transform())
        axis.set_xlim(t[0], t[-1])
        axis.set_xlabel("time [s]")
        legend = axis.legend(handles=handles, loc="upper right", **LEGEND)
        for line, handle in zip(legend.get_lines(), handles):
            if handle.get_label() in COLORS:
                line.set_linewidth(1.6)
    axes[0].set_ylabel(ylabel)
    return figure, axes


def rmse_figure(summary):
    """One panel per estimator, its RMSE over the runs against the spread it reports.
    Filters on the top row, smoothers on the bottom."""
    dt, denied = summary["dt"], summary["denied"]
    t = np.arange(summary["timesteps"]) * dt
    entry = {key[1]: summary[key] for key in summary["estimators"]}

    figure, axes = plt.subplots(2, 2, figsize=(WIDTH, 4.6), sharex=True, sharey=True,
                                layout="constrained")
    for axis, name in zip(axes.flat, ("EKF", "UKF", "ERTS", "URTSS")):
        axis.plot(t, entry[name]["rmse_t"], color=COLORS[name], linewidth=1.0)
        axis.plot(t, entry[name]["sigma_t"], color=COLORS[name], linewidth=1.4, linestyle=DASHED)
        style(axis, denied)
        axis.set_title(name, loc="left")
    for axis in axes[0]:
        axis.text(np.mean(denied), 1.01, "GNSS denied", color=MUTED, ha="center", va="bottom",
                  fontsize=FONT - 0.5, transform=axis.get_xaxis_transform())
    for axis in axes[1]:
        axis.set_xlabel("time [s]")
    for axis in axes[:, 0]:
        axis.set_ylabel("position [m]")
    axes[0, 0].set_xlim(t[0], t[-1])
    axes[0, 0].set_ylim(0, None)
    figure.legend(handles=[
        Line2D([], [], color=TRUTH, linewidth=1.0, label="RMSE over the runs"),
        Line2D([], [], color=TRUTH, linewidth=1.4, linestyle=DASHED,
               label=r"reported $\sqrt{\mathrm{tr}\,P_p}$"),
    ], loc="outside upper center", ncol=2, **LEGEND)
    return figure


def nees_figure(summary):
    runs = summary["runs"]
    tail = (1 - CONFIDENCE) / 2
    band = chi2.ppf([tail, 1 - tail], 2 * runs) / runs
    figure, axes = monte_carlo_figure(summary, "nees_mean", "position NEES", band)
    axes[0].set_yscale("log")
    axes[0].set_ylim(0.5, 300)
    log_ticks(axes[0])
    return figure


# --- driver ------------------------------------------------------------------------

def main():
    case_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else SINGLE_RUN
    summary_path = Path(sys.argv[2]) if len(sys.argv) > 2 else MONTE_CARLO
    out_dir = Path(sys.argv[3]) if len(sys.argv) > 3 else OUT_DIR
    out_dir.mkdir(parents=True, exist_ok=True)

    t, truth, estimates = load_single_run(case_dir)
    limits = shared_limits(truth, estimates)
    for pair, suffix in ((("EKF", "ERTS"), "ekf_erts"), (("UKF", "URTSS"), "ukf_urtss")):
        figure = single_run_figure(t, truth, estimates, pair, limits)
        figure.savefig(out_dir / f"{NAME}_{suffix}.pdf")
        plt.close(figure)

    summary = np.load(summary_path, allow_pickle=True).item()
    for make, suffix in ((rmse_figure, "rmse"), (nees_figure, "nees")):
        figure = make(summary)
        figure.savefig(out_dir / f"{NAME}_monte_carlo_{suffix}.pdf")
        plt.close(figure)


if __name__ == "__main__":
    main()
