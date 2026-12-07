#!/usr/bin/env python3
"""The realistic dive with a matched filter against the same dive with an overconfident one,
from the summary.npy files of monte_carlo_ins_3d.py. The two cases use the same seeds, so the
same truth and the same measurements; only the noise the filter assumes differs.

usage: plot_ins3d_mismatch.py [--out DIR] matched_case mismatched_case

Written to out_dir/results/:

    table_1_accuracy_consistency.tex/.pdf   RMSE, ANEES and time inside the 95% band, matched
                                            and mismatched side by side for every estimator
    table_2_nis.tex/.pdf                    ANIS per sensor, matched and mismatched
    figure_1_nees_over_time.pdf             position, attitude and full NEES over the runs,
                                            filter and smoother, matched and mismatched
    figure_2_position_error_vs_reported.pdf position RMSE against the reported spread, the
                                            mismatched dive, as the poor initialization figure
    figure_2b_error_over_reported.pdf       RMSE over the reported spread for position,
                                            velocity and attitude, matched and mismatched
    figure_3_per_state.pdf                  NEES of every error state, mismatched over matched

and to out_dir/method/:

    table_noise_terms.tex/.pdf              the true noise and what the filter assumes
"""
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402
from plot_ins3d_method_comparison import (COLORS, DASHED, FONT, LEGEND, MUTED, TRUTH,  # noqa: E402
                                          WIDTH, compile_table, style_time, time_axis)
from plot_ins3d_monte_carlo import load, nees_band, position_rmse_figure  # noqa: E402

FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
SENSORS = (("GNSS", 3), ("magnetometer", 1), ("DVL", 3), ("altimeter", 1))
SENSOR_TITLES = {"GNSS": "GNSS", "magnetometer": "Magnetometer", "DVL": "DVL", "altimeter": "Depth"}
CASES = ("matched", r"$0.93\times$")
STATES = (("position", ("N", "E", "D")), ("velocity", ("N", "E", "D")),
          ("attitude", ("roll", "pitch", "yaw")), ("acc. bias", ("x", "y", "z")),
          ("gyro bias", ("x", "y", "z")))
FACTOR = 0.93
BLOCK = 10.0  # seconds, the curves over time are averaged in blocks this long: a 7% shift is
              # smaller than the step-to-step spread of a mean over 100 runs


def smooth(t, values, squared=False):
    """Block averages over BLOCK seconds, a root mean square averaged as its square."""
    block = max(1, int(round(BLOCK / (t[1] - t[0]))))
    n = len(t) // block * block
    v = values[:n].reshape(-1, block)
    return (t[:n].reshape(-1, block).mean(axis=1),
            np.sqrt(np.nanmean(v ** 2, axis=1)) if squared else np.nanmean(v, axis=1))


def pm(mean, half, d, bold=False):
    text = f"{mean:.{d}f}" + r"\,{\scriptsize$\pm$" + f"{half:.{d}f}" + "}"
    return r"\textbf{" + text + "}" if bold else text


def interval(values):
    mean, lo, hi = mc.t_interval(np.asarray(values, float))
    return mean, (hi - lo) / 2, lo, hi


def share_inside(summary, name, part, dof):
    low, high = nees_band(summary, dof)
    curve = summary[name][f"nees_{part}_t"]
    return np.mean((curve >= low) & (curve <= high)) * 100


def table_env(caption, label, body):
    return "\n".join([r"\begin{table}[htbp]", r"  \centering", r"  \small",
                      rf"  \caption{{{caption}}}", rf"  \label{{{label}}}"] + body
                     + [r"\end{table}"]) + "\n"


# --- tables ------------------------------------------------------------------------------------

def accuracy_consistency_table(matched, mismatched):
    M = matched["runs"]
    body = [r"  \setlength{\tabcolsep}{3.5pt}",
            r"  \begin{tabular}{ll cc ccc rrr}", r"    \toprule",
            r"    & & \multicolumn{2}{c}{RMSE} & \multicolumn{3}{c}{ANEES}"
            r" & \multicolumn{3}{c}{inside the band [\%]} \\",
            r"    \cmidrule(lr){3-4} \cmidrule(lr){5-7} \cmidrule(l){8-10}",
            r"    & noise & pos.\ [m] & att.\ [deg] & pos.\ (3) & att.\ (3) & full (15)"
            r" & pos. & att. & full \\"]
    for group in (FILTERS, SMOOTHERS):
        body.append(r"    \midrule")
        for n, name in enumerate(group):
            for case, s in zip(CASES, (matched, mismatched)):
                cells = [pm(*interval(s[name]["rmse"])[:2], 3),
                         pm(*interval(s[name]["attitude_rmse"])[:2], 3)]
                for part, dof in (("position", 3), ("attitude", 3), ("full", 15)):
                    mean, half, lo, hi = interval(s[name][f"anees_{part}"])
                    cells.append(pm(mean, half, 2, bold=not lo <= dof <= hi))
                cells += [f"{share_inside(s, name, part, dof):.1f}"
                          for part, dof in (("position", 3), ("attitude", 3), ("full", 15))]
                label = name if case == CASES[0] else ""
                body.append(f"    {label} & {case} & " + " & ".join(cells) + r" \\")
            if n < len(group) - 1:
                body.append(r"    \addlinespace[2pt]")
    body += [r"    \bottomrule", r"  \end{tabular}"]
    lo3, hi3 = nees_band(matched, 3)
    lo15, hi15 = nees_band(matched, 15)
    caption = (r"[Realistic dive, matched against overconfident noise]{The realistic dive with the"
               r" noise the filter assumes matched to the truth, and at $0.93\times$ the true variance"
               r" of the IMU, DVL and magnetometer, the same 100 seeds. Mean and 95\% interval over"
               rf" {M} runs; the expected ANEES in brackets, bold where its interval excludes it."
               r" Inside the band: the share of time steps where the NEES averaged over the runs is"
               rf" inside its 95\% band, [{lo3:.2f}, {hi3:.2f}] for 3 and [{lo15:.2f}, {hi15:.2f}]"
               r" for 15 degrees of freedom.}")
    return table_env(caption, "tab:ins3d-mismatch", body)


def nis_table(matched, mismatched):
    M = matched["runs"]
    body = [r"  \setlength{\tabcolsep}{4pt}", r"  \begin{tabular}{ll cccc}", r"    \toprule",
            r"    Filter & noise & " + " & ".join(f"{SENSOR_TITLES[s]} \\small({d})" for s, d in SENSORS)
            + r" \\"]
    for n, name in enumerate(FILTERS):
        body.append(r"    \midrule" if n == 0 else r"    \addlinespace[2pt]")
        for case, s in zip(CASES, (matched, mismatched)):
            cells = []
            for sensor, dim in SENSORS:
                mean, half, lo, hi = interval(s["nis"][(name, sensor)])
                cells.append(pm(mean, half, 3, bold=not lo <= dim <= hi))
            body.append(f"    {name if case == CASES[0] else ''} & {case} & " + " & ".join(cells)
                        + r" \\")
    body += [r"    \bottomrule", r"  \end{tabular}"]
    caption = (r"[Realistic dive, measurement consistency, matched against overconfident]{ANIS per"
               r" sensor with the measurement dimension, its expected value, in brackets; mean and"
               rf" 95\% interval over {M} runs of each run's mean NIS, bold where the interval"
               r" excludes the expected value. The GNSS and the depth sensor are matched in both"
               r" cases. A filter that assumes $0.93\times$ the true variance expects"
               r" $1/0.93 = 1.075$ times the dimension.}")
    return table_env(caption, "tab:ins3d-mismatch-nis", body)


def noise_table(matched_config, mismatched_config):
    true_text, filter_text = matched_config.read_text(), mismatched_config.read_text()

    def first(text, key):
        match = re.search(rf"^{key}:\s*\[?\s*([-+0-9.eE]+)", text, flags=re.M)
        return float(match.group(1)) if match else None

    rows = (("IMU", "gyro white noise (ARW)", "gyro_white_noise_intensity", r"rad$^2$/s"),
            ("", "accelerometer white noise (VRW)", "accelerometer_white_noise_intensity",
             r"(m/s$^2$)$^2$\,s"),
            ("", "gyro bias instability", "gyro_noise_variance", r"(rad/s)$^2$"),
            ("", "accelerometer bias instability", "accelerometer_noise_variance", r"(m/s$^2$)$^2$"),
            ("Aiding", "DVL", "dvl_noise_variance", r"(m/s)$^2$"),
            ("", "magnetometer (heading)", "magnetometer_noise_variance", r"rad$^2$"),
            ("", "GNSS", "gnss_noise_variance", r"m$^2$"),
            ("", "depth sensor", "altimeter_noise_variance", r"m$^2$"))
    body = [r"  \begin{tabular}{ll l rr r}", r"    \toprule",
            r"    & term & unit & truth & filter & filter / truth \\"]
    for group, label, key, unit in rows:
        if group:
            body.append(r"    \midrule")
        truth = first(true_text, key)
        assumed = first(filter_text, "filter_" + key) or first(filter_text, key)
        body.append(f"    {group} & {label} & {unit} & ${sci(truth)}$ & ${sci(assumed)}$"
                    f" & {assumed / truth:.2f} \\\\")
    body += [r"    \bottomrule", r"  \end{tabular}"]
    caption = (r"[Noise of the overconfident dive]{The noise of the realistic dive: what the"
               r" simulation draws (the datasheet values) and what the overconfident filter assumes."
               r" Every value is a variance, or a variance per second for the white noise; the"
               r" factor 0.93 on the variance is $\sqrt{0.93} = 0.964$ on the standard deviation,"
               r" so the real noise is 7.5\% larger in variance and 3.7\% in standard deviation."
               r" The bias time constants (1000\,s) and the prior $P_0$ are the same in both.}")
    return table_env(caption, "tab:ins3d-mismatch-noise", body)


def sci(value):
    mantissa, exponent = f"{value:.3e}".split("e")
    exponent = int(exponent)
    if -2 <= exponent <= 2:
        return f"{value:.4g}"
    return rf"{float(mantissa):.3f} \times 10^{{{exponent}}}"


# --- figures -----------------------------------------------------------------------------------

def legend_matched(figure, names, extra=()):
    entries = [Line2D([], [], color=COLORS[n], linewidth=1.4, label=label)
               for n, label in names]
    entries += [Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED, label="matched"),
                Line2D([], [], color=TRUTH, linewidth=1.0, label=r"$0.93\times$ variance")]
    entries += list(extra)
    figure.legend(handles=entries, loc="outside upper center", ncol=min(len(entries), 3),
                  **{**LEGEND, "handlelength": 1.8, "columnspacing": 1.2})


def nees_figure(matched, mismatched):
    """The three families coincide to three digits, so the extended one stands for them."""
    t = time_axis(matched)
    parts = (("position", 3), ("attitude", 3), ("full", 15))
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH, 5.4), sharex=True, layout="constrained")
    for row, (part, dof) in enumerate(parts):
        low, high = nees_band(matched, dof)
        curves = [np.array([low * 0.9, high * 1.1])]
        for col, name in enumerate(("EKF", "ERTS")):
            axis = axes[row, col]
            style_time(axis, matched, label_denied=row == 0)
            axis.axhspan(low, high, color=MUTED, alpha=0.35, linewidth=0, zorder=1)
            axis.axhline(dof, color=TRUTH, linewidth=0.6, zorder=1)
            for s, style in ((matched, DASHED), (mismatched, "-")):
                tt, v = smooth(t, s[name][f"nees_{part}_t"])
                axis.plot(tt, v, color=COLORS[name], linestyle=style,
                          linewidth=1.0 if style == "-" else 0.9, zorder=2)
                curves.append(v)
            if row == 0:
                axis.set_title(("Filters" if col == 0 else "Smoothers"), loc="left",
                               fontweight="bold", pad=12)
            if row == 2:
                axis.set_xlabel("time [s]")
        values = np.concatenate(curves)
        span = max(np.percentile(values, 99.5) - dof, dof - np.percentile(values, 0.5))
        for axis in axes[row]:
            axis.set_ylim(dof - 1.15 * span, dof + 1.15 * span)
        axes[row, 0].set_ylabel(f"{part} NEES")
    axes[0, 0].set_xlim(t[0], t[-1])
    legend_matched(figure, (("EKF", "EKF = UKF = IEKF"), ("ERTS", "ERTS = URTSS = IEKS")),
                   [Patch(color=MUTED, alpha=0.35, linewidth=0,
                          label=f"95% band of one time step, {matched['runs']} runs")])
    return figure


def spread(summary, name, block):
    """RMSE and reported spread over the runs of one block of the error state."""
    if block == "position":
        return summary[name]["rmse_t"], summary[name]["sigma_t"]
    columns = {"velocity": slice(3, 6), "attitude": slice(6, 9)}[block]
    return (np.sqrt(np.sum(summary[name]["component_rmse_t"][:, columns] ** 2, axis=1)),
            np.sqrt(np.sum(summary[name]["component_sigma_t"][:, columns] ** 2, axis=1)))


def ratio_figure(matched, mismatched):
    t = time_axis(matched)
    blocks = ("position", "velocity", "attitude")
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 3.9), sharex=True, sharey=True,
                                layout="constrained")
    for row, name in enumerate(("EKF", "ERTS")):
        for col, block in enumerate(blocks):
            axis = axes[row, col]
            style_time(axis, matched, label_denied=row == 0)
            axis.axhline(1.0, color=TRUTH, linewidth=0.6, zorder=1)
            axis.axhline(1 / np.sqrt(FACTOR), color=MUTED, linewidth=0.8, linestyle=(0, (1, 1.5)),
                         zorder=1)
            for s, style in ((matched, DASHED), (mismatched, "-")):
                rmse, sigma = spread(s, name, block)
                tt, r = smooth(t, rmse, squared=True)
                _, g = smooth(t, sigma, squared=True)
                axis.plot(tt, r / g, color=COLORS[name], linestyle=style,
                          linewidth=1.0 if style == "-" else 0.9, zorder=2)
            if row == 0:
                axis.set_title(block, loc="left", fontweight="bold", pad=12)
            if row == 1:
                axis.set_xlabel("time [s]")
        axes[row, 0].set_ylabel(f"{name}: RMSE / reported")
    axes[0, 0].set_ylim(0.85, 1.2)
    axes[0, 0].set_xlim(t[0], t[-1])
    legend_matched(figure, (("EKF", "EKF"), ("ERTS", "ERTS")),
                   [Line2D([], [], color=MUTED, linewidth=0.8, linestyle=(0, (1, 1.5)),
                           label=r"$1/\sqrt{0.93}$")])
    return figure


def per_state_figure(matched, mismatched):
    """Time average of the squared error over the reported variance, each state on its own,
    mismatched over matched. The two cases share their seeds and their errors to 0.1%, so the
    ratio is that of the reported variances."""
    labels, groups = [], []
    for block, axes_names in STATES:
        for a in axes_names:
            labels.append(a)
            groups.append(block)
    x = np.arange(len(labels)) + np.repeat(np.arange(len(STATES)) * 0.8, 3)
    figure, axis = plt.subplots(figsize=(WIDTH, 2.5), layout="constrained")
    for k, name in enumerate(("EKF", "ERTS")):
        ratio = []
        for s in (matched, mismatched):
            e2, v2 = s[name]["component_rmse_t"] ** 2, s[name]["component_sigma_t"] ** 2
            ratio.append(np.mean(e2, axis=0) / np.mean(v2, axis=0))
        axis.bar(x + (k - 0.5) * 0.38, ratio[1] / ratio[0], width=0.36, color=COLORS[name],
                 label=name, zorder=2)
    axis.axhline(1.0, color=TRUTH, linewidth=0.6, zorder=1)
    axis.axhline(1 / FACTOR, color=MUTED, linewidth=0.8, linestyle=(0, (1, 1.5)), zorder=1)
    axis.text(x[-1] + 0.6, 1 / FACTOR, "1/0.93", color=MUTED, va="center", fontsize=FONT - 1)
    axis.set_xticks(x, labels, fontsize=FONT - 1)
    for g, (block, _) in enumerate(STATES):
        axis.text(x[3 * g + 1], -0.2, block, transform=axis.get_xaxis_transform(), ha="center",
                  va="top")
    axis.set_ylim(0.98, 1.1)
    axis.set_ylabel("NEES, 0.93× over matched")
    axis.spines[["top", "right"]].set_visible(False)
    axis.grid(axis="y", color=MUTED, alpha=0.25, linewidth=0.5)
    axis.legend(loc="upper left", ncol=2, **LEGEND)
    return figure


def save(figure, path):
    figure.savefig(path)
    plt.close(figure)
    print(path)


def write_table(tex, path):
    path.write_text(tex)
    compile_table(tex, path.with_suffix(".pdf"))
    print(path)


def main():
    arguments = sys.argv[1:]
    out = Path.home() / "Desktop/INS3D_noise_mismatch"
    if "--out" in arguments:
        i = arguments.index("--out")
        out = Path(arguments[i + 1])
        del arguments[i:i + 2]
    matched_dir, mismatched_dir = (Path(a).resolve() for a in arguments)
    matched, mismatched = load(matched_dir), load(mismatched_dir)
    assert list(matched["seeds"]) == list(mismatched["seeds"]), "the cases need the same seeds"
    results, method = out / "results", out / "method"
    results.mkdir(parents=True, exist_ok=True)
    method.mkdir(parents=True, exist_ok=True)

    write_table(accuracy_consistency_table(matched, mismatched),
                results / "table_1_accuracy_consistency.tex")
    write_table(nis_table(matched, mismatched), results / "table_2_nis.tex")
    save(nees_figure(matched, mismatched), results / "figure_1_nees_over_time.pdf")
    save(position_rmse_figure(mismatched), results / "figure_2_position_error_vs_reported.pdf")
    save(ratio_figure(matched, mismatched), results / "figure_2b_error_over_reported.pdf")
    save(per_state_figure(matched, mismatched), results / "figure_3_per_state.pdf")
    write_table(noise_table(matched_dir / "config.yaml", mismatched_dir / "config.yaml"),
                method / "table_noise_terms.tex")


if __name__ == "__main__":
    main()
