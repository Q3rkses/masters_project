"""Tables of the 3D INS Monte Carlo results: accuracy, NEES consistency and ANIS per case,
and an overview over the cases.

usage: python3 scripts/make_ins3d_tables.py [--out DIR] [case_dir ...]

Every value is the mean over the runs with the half-width of its 95% t-interval, the same
convention as the tables of plot_ins3d_monte_carlo.py. Reads monte_carlo/data/per_run.csv
and, for the share of time inside the chi-square band (which needs the time series),
monte_carlo/stats.txt. Writes per case <case>_{accuracy,consistency,anis}.tex, overview.tex,
all_tables.pdf (every table with its caption) and tables.md.
"""
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy.stats import t as student_t

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = Path.home() / "Desktop/Proposed_Figures/5_tables"
DEFAULT_CASES = ["exaggerated_poor_initialization", "post_initialization", "realistic_long_dive",
                 "realistic_long_dive_overconfident"]
CASE_TITLES = {
    "exaggerated_poor_initialization": "Poor initialization",
    "post_initialization": "Calibrated",
    "realistic_long_dive": "Realistic 30 min dive",
    "realistic_long_dive_overconfident": "Realistic dive, overconfident",
}
CASE_NOTES = {
    "exaggerated_poor_initialization": "86$^\\circ$ heading error at the start, a magnetometer fix only every"
                                       " 30--60\\,s, GNSS denied 45--255\\,s",
    "post_initialization": "correct start from a small calibration uncertainty, a magnetometer every"
                           " 0.2--0.5\\,s, GNSS denied 45--255\\,s",
    "realistic_long_dive": "STIM300 IMU, Nucleus1000 DVL, standalone GNSS, calibrated start, GNSS denied"
                           " 60--1740\\,s",
    "realistic_long_dive_overconfident": "the realistic dive, but the filters assume 0.93 times the true noise"
                                         " variance of the IMU, DVL and magnetometer",
}
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
ACCURACY = (("rmse", "RMSE"), ("outage_rmse", "RMSE outage"), ("mae", "MAE"),
            ("attitude_rmse", "RMSE"), ("attitude_mae", "MAE"), ("yaw_rmse", "RMSE yaw"))
NEES = (("position", 3), ("velocity", 3), ("attitude", 3), ("full", 15))
SENSORS = (("gnss", "GNSS", 3), ("magnetometer", "Magnetometer", 1), ("dvl", "DVL", 3),
           ("altimeter", "Altimeter", 1))
CONFIDENCE = 0.95


def t_interval(values):
    values = values[~np.isnan(values)]
    mean = values.mean()
    half = student_t.ppf(0.5 + CONFIDENCE / 2, len(values) - 1) * values.std(ddof=1) / np.sqrt(len(values))
    return mean, half


def digits(values):
    """Decimals so that about three significant digits show, from 1 to 4."""
    return int(np.clip(2 - np.floor(np.log10(max(np.nanmean(np.abs(values)), 1e-9))), 1, 4))


def load(case_dir):
    mc = case_dir / "monte_carlo"
    header, *rows = (mc / "data/per_run.csv").read_text().strip().splitlines()
    names = header.split(",")
    data = np.array([[float(v) if v else np.nan for v in r.split(",")] for r in rows])
    columns = {n: data[:, i] for i, n in enumerate(names)}
    # share of timesteps the run-averaged NEES is inside the band, from stats.txt
    inside, kind = {}, None
    for line in (mc / "stats.txt").read_text().splitlines():
        m = re.match(r"(position|velocity|attitude|full) NEES", line)
        if m:
            kind = m.group(1)
            continue
        m = re.match(r"\s+(\w+)\s+[\d.]+\s+\[.*\]\s+([\d.]+)% inside", line)
        if m and kind:
            inside[(m.group(1), kind)] = float(m.group(2))
    runs = len(rows)
    first_line = (mc / "stats.txt").read_text().splitlines()[1]
    return dict(columns=columns, inside=inside, runs=runs, info=first_line)


def cell(mean, half, d, bold=False):
    text = f"{mean:.{d}f} \\pm {half:.{d}f}"
    return f"$\\mathbf{{{text}}}$" if bold else f"${text}$"


# --- tables ------------------------------------------------------------------------------------

def accuracy_table(case, s):
    c = s["columns"]
    head = [r"\begin{tabular}{l ccc ccc}", r"\toprule",
            r" & \multicolumn{3}{c}{Position [m]} & \multicolumn{3}{c}{Attitude [$^\circ$]} \\",
            r"\cmidrule(lr){2-4} \cmidrule(lr){5-7}",
            r"Estimator & RMSE & RMSE outage & MAE & RMSE & MAE & RMSE yaw \\"]
    stats = {(n, k): t_interval(c[f"{n.lower()}_{k}"]) for n in FILTERS + SMOOTHERS for k, _ in ACCURACY}
    d = {k: digits(np.array([stats[(n, k)][0] for n in FILTERS + SMOOTHERS])) for k, _ in ACCURACY}
    best = {}
    for group in (FILTERS, SMOOTHERS):
        for k, _ in ACCURACY:
            best[(group, k)] = min(group, key=lambda n: stats[(n, k)][0])
    lines, md = [], []
    for group in (FILTERS, SMOOTHERS):
        lines.append(r"\midrule")
        for n in group:
            cells = [cell(*stats[(n, k)], d[k], bold=best[(group, k)] == n and lower_is_clear(stats, group, k))
                     for k, _ in ACCURACY]
            lines.append(f"{n} & " + " & ".join(cells) + r" \\")
            md.append(f"| {n} | " + " | ".join(f"{stats[(n, k)][0]:.{d[k]}f} ± {stats[(n, k)][1]:.{d[k]}f}"
                                               for k, _ in ACCURACY) + " |")
    caption = (f"Accuracy on the {CASE_TITLES[case].lower()} case ({CASE_NOTES[case]}). Mean and 95\\% interval"
               f" over {s['runs']} Monte Carlo runs of each run's time-averaged error. Bold: the lowest of the"
               " filters and of the smoothers, where its interval does not overlap the next best.")
    md_head = ["| Estimator | Pos. RMSE [m] | Pos. RMSE outage [m] | Pos. MAE [m] | Att. RMSE [°] | Att. MAE [°] | Yaw RMSE [°] |",
               "|---|---|---|---|---|---|---|"]
    return caption, head + lines + [r"\bottomrule", r"\end{tabular}"], md_head + md


def lower_is_clear(stats, group, k):
    """True when the best mean's interval does not overlap the runner-up's."""
    ranked = sorted(group, key=lambda n: stats[(n, k)][0])
    (m0, h0), (m1, h1) = stats[(ranked[0], k)], stats[(ranked[1], k)]
    return m0 + h0 < m1 - h1


def consistency_table(case, s):
    c = s["columns"]
    head = [r"\begin{tabular}{l cccc cccc}", r"\toprule",
            r" & \multicolumn{4}{c}{ANEES} & \multicolumn{4}{c}{Time inside the 95\% band [\%]} \\",
            r"\cmidrule(lr){2-5} \cmidrule(lr){6-9}",
            r"Estimator & position & velocity & attitude & full & position & velocity & attitude & full \\",
            r" & \small(3) & \small(3) & \small(3) & \small(15) & & & & \\"]
    lines, md = [], []
    for group in (FILTERS, SMOOTHERS):
        lines.append(r"\midrule")
        for n in group:
            cells, mdc = [], []
            for kind, expected in NEES:
                mean, half = t_interval(c[f"{n.lower()}_anees_{kind}"])
                d = 1 if expected == 15 or mean >= 10 else 2
                off = abs(mean - expected) > half
                cells.append(cell(mean, half, d, bold=off))
                mdc.append(f"{'**' if off else ''}{mean:.{d}f} ± {half:.{d}f}{'**' if off else ''}")
            for kind, _ in NEES:
                share = s["inside"].get((n, kind), np.nan)
                cells.append(f"{share:.0f}")
                mdc.append(f"{share:.0f}")
            lines.append(f"{n} & " + " & ".join(cells) + r" \\")
            md.append(f"| {n} | " + " | ".join(mdc) + " |")
    caption = (f"Consistency on the {CASE_TITLES[case].lower()} case. ANEES with its expected value in brackets,"
               f" mean and 95\\% interval over {s['runs']} runs; bold where the interval excludes the expected"
               " value (above: overconfident, below: underconfident). Right: share of the timesteps where the"
               " NEES averaged over the runs lies inside its 95\\% chi-square band.")
    md_head = ["| Estimator | ANEES pos. (3) | ANEES vel. (3) | ANEES att. (3) | ANEES full (15) | in band pos. [%] | vel. | att. | full |",
               "|---|---|---|---|---|---|---|---|---|"]
    return caption, head + lines + [r"\bottomrule", r"\end{tabular}"], md_head + md


def anis_table(case, s):
    c = s["columns"]
    head = [r"\begin{tabular}{l cccc}", r"\toprule",
            "Filter & " + " & ".join(f"{label} \\small({e})" for _, label, e in SENSORS) + r" \\",
            r"\midrule"]
    lines, md = [], []
    for n in FILTERS:
        cells, mdc = [], []
        for key, _, expected in SENSORS:
            mean, half = t_interval(c[f"{n.lower()}_anis_{key}"])
            d = 2 if mean < 10 else 1
            off = abs(mean - expected) > half
            cells.append(cell(mean, half, d + 1 if mean < 10 else d, bold=off))
            mdc.append(f"{'**' if off else ''}{mean:.{d + 1}f} ± {half:.{d + 1}f}{'**' if off else ''}")
        lines.append(f"{n} & " + " & ".join(cells) + r" \\")
        md.append(f"| {n} | " + " | ".join(mdc) + " |")
    caption = (f"Measurement consistency on the {CASE_TITLES[case].lower()} case: ANIS per sensor with the"
               f" measurement dimension (its expected value) in brackets, mean and 95\\% interval over"
               f" {s['runs']} runs; bold where the interval excludes the expected value. The smoothers reuse"
               " the filters' innovations, so only the filters are listed.")
    md_head = ["| Filter | " + " | ".join(f"{label} ({e})" for _, label, e in SENSORS) + " |",
               "|---|---|---|---|---|"]
    return caption, head + lines + [r"\bottomrule", r"\end{tabular}"], md_head + md


def overview_table(cases, summaries):
    head = [r"\begin{tabular}{ll ccc cc}", r"\toprule",
            r" & & \multicolumn{3}{c}{RMSE} & \multicolumn{2}{c}{ANEES} \\",
            r"\cmidrule(lr){3-5} \cmidrule(lr){6-7}",
            r"Case & Estimator & position [m] & attitude [$^\circ$] & yaw [$^\circ$] & position \small(3)"
            r" & full \small(15) \\"]
    lines, md = [], []
    for case, s in zip(cases, summaries):
        c = s["columns"]
        lines.append(r"\midrule")
        names = FILTERS + SMOOTHERS
        dd = {k: digits(np.array([np.nanmean(c[f"{n.lower()}_{k}"]) for n in names]))
              for k in ("rmse", "attitude_rmse", "yaw_rmse")}
        for i, n in enumerate(names):
            label = (rf"\multirow{{6}}{{*}}{{\parbox{{2.4cm}}{{\raggedright {CASE_TITLES[case]}}}}}" if i == 0 else "")
            cells = [cell(*t_interval(c[f"{n.lower()}_{k}"]), dd[k]) for k in ("rmse", "attitude_rmse", "yaw_rmse")]
            mdc = [f"{t_interval(c[f'{n.lower()}_{k}'])[0]:.{dd[k]}f}" for k in ("rmse", "attitude_rmse", "yaw_rmse")]
            for kind, expected in (("position", 3), ("full", 15)):
                mean, half = t_interval(c[f"{n.lower()}_anees_{kind}"])
                d = 1 if expected == 15 or mean >= 10 else 2
                off = abs(mean - expected) > half
                cells.append(cell(mean, half, d, bold=off))
                mdc.append(f"{'**' if off else ''}{mean:.{d}f}{'**' if off else ''}")
            if i == 3:
                lines.append(r"\cmidrule(l){2-7}")
            lines.append(f"{label} & {n} & " + " & ".join(cells) + r" \\")
            md.append(f"| {CASE_TITLES[case] if i == 0 else ''} | {n} | " + " | ".join(mdc) + " |")
    caption = ("The three cases side by side: position, attitude and yaw RMSE and the position and full-state"
               " ANEES of the six estimators, mean and 95\\% interval over 100 Monte Carlo runs each. Bold ANEES:"
               " the interval excludes the expected value.")
    md_head = ["| Case | Estimator | Pos. RMSE [m] | Att. RMSE [°] | Yaw RMSE [°] | ANEES pos. (3) | ANEES full (15) |",
               "|---|---|---|---|---|---|---|"]
    return caption, head + lines + [r"\bottomrule", r"\end{tabular}"], md_head + md


# --- output ------------------------------------------------------------------------------------

def table_env(caption, body, label):
    return "\n".join([r"\begin{table}[htbp]", r"    \centering", rf"    \caption{{{caption}}}",
                      rf"    \label{{tab:{label}}}", r"    \small", r"    \setlength{\tabcolsep}{4pt}"]
                     + ["    " + line for line in body] + [r"\end{table}"]) + "\n"


PREAMBLE = (r"\usepackage{booktabs}" "\n" r"\usepackage{multirow}" "\n" r"\usepackage{amsmath}" "\n")


def pdflatex(document, path):
    with tempfile.TemporaryDirectory() as scratch:
        (Path(scratch) / "t.tex").write_text(document)
        result = subprocess.run(["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "t.tex"],
                                cwd=scratch, capture_output=True, text=True)
        if result.returncode:
            sys.exit(result.stdout[-2000:])
        shutil.move(Path(scratch) / "t.pdf", path)


def standalone(body, path):
    pdflatex(r"\documentclass[border=6pt]{standalone}" "\n" + PREAMBLE + r"\begin{document}" "\n"
             + "\n".join(body) + "\n" r"\end{document}" "\n", path)


def main():
    arguments = sys.argv[1:]
    out = OUT_DIR
    if "--out" in arguments:
        i = arguments.index("--out")
        out = Path(arguments[i + 1])
        del arguments[i:i + 2]
    case_dirs = [Path(a).resolve() for a in arguments] or [
        ROOT / "results/INS3D" / c / "comparison/figure_eight" for c in DEFAULT_CASES]
    out.mkdir(parents=True, exist_ok=True)
    cases = [d.parent.parent.name for d in case_dirs]
    summaries = [load(d) for d in case_dirs]

    environments, markdown = [], ["# 3D INS Monte Carlo tables", "",
                                  "Mean ± half-width of the 95 % t-interval over the runs. "
                                  "Bold ANEES/ANIS: the interval excludes the expected value.", ""]
    caption, body, md = overview_table(cases, summaries)
    (out / "overview.tex").write_text(table_env(caption, body, "ins3d-mc-overview"))
    standalone(body, out / "overview.pdf")
    environments.append(table_env(caption, body, "ins3d-mc-overview"))
    markdown += ["## Overview", "", *md, ""]
    for case, s in zip(cases, summaries):
        markdown += [f"## {CASE_TITLES[case]}", "", f"`{case}`: {s['info']}", ""]
        for kind, make in (("accuracy", accuracy_table), ("consistency", consistency_table),
                           ("anis", anis_table)):
            caption, body, md = make(case, s)
            label = f"ins3d-mc-{case.replace('_', '-')}-{kind}"
            env = table_env(caption, body, label)
            (out / f"{case}_{kind}.tex").write_text(env)
            standalone(body, out / f"{case}_{kind}.pdf")
            environments.append(env)
            markdown += [f"### {kind.capitalize() if kind != 'anis' else 'ANIS'}", "", *md, ""]
            print(out / f"{case}_{kind}.tex")
    document = (r"\documentclass[a4paper,11pt]{article}" "\n" r"\usepackage[margin=1.6cm,landscape]{geometry}"
                "\n" + PREAMBLE + r"\usepackage{caption}" "\n" r"\captionsetup{width=0.9\linewidth}" "\n"
                r"\begin{document}" "\n" + "\n\\clearpage\n".join(environments) + r"\end{document}" "\n")
    pdflatex(document, out / "all_tables.pdf")
    (out / "tables.md").write_text("\n".join(markdown))
    print(out / "all_tables.pdf")
    print(out / "tables.md")


if __name__ == "__main__":
    main()
