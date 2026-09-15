#!/usr/bin/env python3
"""Tables and plots from run_bench / bench_ik / pick_place CSVs -> summary.md (the only source of README numbers).

  python3 rv8crl_bench/report/make_report.py --results results/<run>
"""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

TIERS = ["easy", "medium", "hard"]


def wilson(k, n, z=1.96):
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return centre - half, centre + half


def pct(values, q):
    return float(np.percentile(values, q)) if len(values) else float("nan")


def f(x, digits=2):
    return "–" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{digits}f}"


def load(path):
    return list(csv.DictReader(path.open())) if path.exists() else []


def planning_tables(rows, timeout):
    groups = defaultdict(list)
    for r in rows:
        groups[(r["planner"], r["goal_type"], r["ik"], r["tier"])].append(r)
        groups[(r["planner"], r["goal_type"], r["ik"], "all")].append(r)
    configs = sorted({k[:3] for k in groups}, key=lambda c: (c[1], c[2], c[0]))
    lines = ["| Planner | Goal | IK | Tier | Success % [95% CI] | n | p50 / p95 / p99 time (s, failures = timeout) | "
             "p95 time, successes only (s) | Joint path ratio (median) | Duration (s, median) | Min clearance (m, median) |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    summary = {}
    for config in configs:
        for tier in TIERS + ["all"]:
            g = groups.get((*config, tier), [])
            if not g:
                continue
            n = len(g)
            ok = [r for r in g if r["success"] == "1"]
            k = len(ok)
            lo, hi = wilson(k, n)
            censored = [float(r["plan_time_s"]) if r["success"] == "1" else timeout for r in g]
            succ_times = [float(r["plan_time_s"]) for r in ok]
            med = lambda key: float(np.median([float(r[key]) for r in ok if r[key] != "nan"])) if ok else float("nan")
            summary[(*config, tier)] = dict(success=k / n, lo=lo, hi=hi, n=n, p95=pct(censored, 95),
                                            p95_success=pct(succ_times, 95))
            lines.append(
                f"| {config[0]} | {config[1]} | {config[2]} | {tier} | {100 * k / n:.1f} [{100 * lo:.1f}, {100 * hi:.1f}] | {n} | "
                f"{f(pct(censored, 50), 3)} / {f(pct(censored, 95), 3)} / {f(pct(censored, 99), 3)} | {f(pct(succ_times, 95), 3)} | "
                f"{f(med('joint_path_ratio'))} | {f(med('duration_s'))} | {f(med('min_clearance_m'), 3)} |")
    return lines, summary


def repeatability(rows):
    """Median over queries of the coefficient of variation across repeats (successful repeats only)."""
    by_query = defaultdict(list)
    for r in rows:
        if r["success"] == "1":
            by_query[(r["planner"], r["goal_type"], r["ik"], r["query_id"])].append(r)
    cv = defaultdict(lambda: {"time": [], "path": []})
    for (planner, goal, ik, _), g in by_query.items():
        if len(g) < 2:
            continue
        for key, col in (("time", "plan_time_s"), ("path", "joint_path_rad")):
            v = np.array([float(r[col]) for r in g])
            if v.mean() > 0:
                cv[(planner, goal, ik)][key].append(v.std(ddof=1) / v.mean())
    lines = ["| Planner | Goal | IK | CV of planning time (median over queries) | CV of joint path length (median) |",
             "|---|---|---|---|---|"]
    for config in sorted(cv, key=lambda c: (c[1], c[2], c[0])):
        lines.append(f"| {config[0]} | {config[1]} | {config[2]} | {f(float(np.median(cv[config]['time'])))} | "
                     f"{f(float(np.median(cv[config]['path'])))} |")
    return lines


def failure_breakdown(rows):
    counts = defaultdict(lambda: defaultdict(int))
    for r in rows:
        config = (r["planner"], r["goal_type"], r["ik"])
        if r["success"] == "1":
            continue
        if r["planner_success"] == "0":
            counts[config]["planner reported failure"] += 1
        elif r["path_valid"] == "0":
            counts[config]["returned path in collision / out of bounds"] += 1
            counts[config]["gripper link involved"] += "gripper_" in r.get("invalid_reason", "")
        elif r["goal_satisfied"] == "0":
            counts[config]["returned path misses the goal"] += 1
    lines = ["| Planner | Goal | IK | Planner reported failure | Returned path invalid (gripper link in contact) | Returned path misses goal |",
             "|---|---|---|---|---|---|"]
    for config in sorted(counts, key=lambda c: (c[1], c[2], c[0])):
        c = counts[config]
        lines.append(f"| {config[0]} | {config[1]} | {config[2]} | {c['planner reported failure']} | "
                     f"{c['returned path in collision / out of bounds']} ({c['gripper link involved']}) | {c['returned path misses the goal']} |")
    return lines


def ik_table(rows):
    by = defaultdict(list)
    for r in rows:
        by[r["solver"]].append(r)
    lines = ["| Solver | Solve rate % | p50 (µs) | p99 (µs) | max (µs) | max position error (m) | max rotation error (rad) | mean solutions returned |",
             "|---|---|---|---|---|---|---|---|"]
    for solver, g in by.items():
        ok = [r for r in g if r["success"] == "1"]
        t = [float(r["time_us"]) for r in ok]
        lines.append(
            f"| {solver} | {100 * len(ok) / len(g):.2f} | {f(pct(t, 50), 1)} | {f(pct(t, 99), 1)} | {f(pct(t, 100), 1)} | "
            f"{max((float(r['pos_err_m']) for r in ok), default=float('nan')):.2e} | "
            f"{max((float(r['rot_err_rad']) for r in ok), default=float('nan')):.2e} | "
            f"{f(float(np.mean([int(r['n_solutions']) for r in ok])) if ok else float('nan'))} |")
    return lines


def task_table(rows):
    totals = [r for r in rows if r["step"] == "TOTAL"]
    if not totals:
        return []
    ok = [r for r in totals if r["success"] == "1"]
    cycles = [float(r["seconds"]) for r in ok]
    lo, hi = wilson(len(ok), len(totals))
    failed_steps = defaultdict(int)
    for r in rows:
        if r["step"] != "TOTAL" and r["success"] == "0":
            failed_steps[r["step"]] += 1
    lines = ["| Runs | Successes | Success % [95% CI] | Cycle time mean (s) | Cycle time p95 (s) | Failed steps |",
             "|---|---|---|---|---|---|",
             f"| {len(totals)} | {len(ok)} | {100 * len(ok) / len(totals):.1f} [{100 * lo:.1f}, {100 * hi:.1f}] | "
             f"{f(float(np.mean(cycles)) if cycles else float('nan'))} | {f(pct(cycles, 95))} | "
             f"{', '.join(f'{k}: {v}' for k, v in failed_steps.items()) or 'none'} |"]
    return lines


def plot(summary, path):
    """Success rate vs p95 planning time of the successful plans: rows = goal type, columns = tier.
    One colour per planner, marker = IK profile (pose goals only)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    planners = sorted({k[0] for k in summary})
    colours = {name: plt.get_cmap("tab10")(i % 10) for i, name in enumerate(planners)}
    markers = {"kdl": "o", "analytic": "s"}
    goals = [g for g in ("joint", "pose") if any(k[1] == g for k in summary)]
    fig, axes = plt.subplots(len(goals), 3, figsize=(14, 4.2 * len(goals)), sharey=True, squeeze=False)
    for row, goal in zip(axes, goals):
        for ax, tier in zip(row, TIERS):
            for (planner, g, ik, t), s in sorted(summary.items()):
                if g != goal or t != tier or math.isnan(s["p95_success"]):
                    continue
                ax.errorbar(s["p95_success"], 100 * s["success"],
                            yerr=[[100 * (s["success"] - s["lo"])], [100 * (s["hi"] - s["success"])]],
                            fmt=markers.get(ik, "x") if goal == "pose" else "o", color=colours[planner], capsize=3,
                            markersize=7, label=planner if goal == "joint" else f"{planner} ({ik})")
            ax.set_xscale("log")
            ax.set_title(f"{goal} goals, {tier} queries")
            ax.grid(alpha=0.3, which="both")
            ax.set_ylim(-5, 105)
        row[0].set_ylabel("success % (Wilson 95% CI)")
        handles, labels = row[-1].get_legend_handles_labels()
        for ax in row[:-1]:  # a tier can miss a planner (no successes); collect labels from all columns
            for h, l in zip(*ax.get_legend_handles_labels()):
                if l not in labels:
                    handles.append(h)
                    labels.append(l)
        order = sorted(range(len(labels)), key=lambda i: labels[i])
        row[-1].legend([handles[i] for i in order], [labels[i] for i in order], loc="center left",
                       bbox_to_anchor=(1.02, 0.5), fontsize=8, frameon=False)
    for ax in axes[-1]:
        ax.set_xlabel("p95 planning time of successful plans (s, log)")
    fig.tight_layout()
    fig.savefig(path, dpi=110, bbox_inches="tight")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--results", type=Path, required=True)
    ap.add_argument("--timeout", type=float, default=2.0)
    args = ap.parse_args()
    r = args.results
    out = [f"# Results — {r.name}", "", "Generated by `rv8crl_bench/report/make_report.py`; environment in `env.json`.", ""]

    ik_rows = load(r / "ik.csv")
    if ik_rows:
        out += ["## IK (M1–M3)", "", *ik_table(ik_rows), ""]
    comp = load(r / "ik_completeness.csv")
    if comp:
        covered = sum(row["analytic_covers_reference"] == "1" for row in comp)
        frac = np.mean([min(int(row["analytic_n"]), max(int(row["reference_n"]), 1)) / max(int(row["reference_n"]), 1) for row in comp])
        single = np.mean([1 / max(int(row["reference_n"]), 1) for row in comp])
        out += ["## IK completeness (M4)", "",
                f"{len(comp)} poses; reference = distinct solutions found by KDL and pick_ik from 200 random seeds each.", "",
                "| Solver | Mean fraction of reference solutions | Poses where a reference solution is missing |", "|---|---|---|",
                f"| analytic | {frac:.4f} | {len(comp) - covered} |", f"| KDL / pick_ik (one solution per call) | {single:.4f} | – |",
                f"", f"Mean reference solutions per pose: {np.mean([int(row['reference_n']) for row in comp]):.2f}; "
                     f"mean analytic solutions per pose: {np.mean([int(row['analytic_n']) for row in comp]):.2f}.", ""]

    plan_rows = []
    for p in sorted(r.glob("plan_*.csv")):
        plan_rows += load(p)
    if plan_rows:
        lines, summary = planning_tables(plan_rows, args.timeout)
        out += ["## Planning (M5–M10)", "", f"{len(plan_rows)} planning calls. Success = planner reported success, "
                "independent dense re-validation passed and the final state satisfies the goal.", "", *lines, "",
                "![success vs p95 planning time of successful plans](planning.png)", "",
                "## Failure causes", "", *failure_breakdown(plan_rows), "",
                "## Repeatability (M11a)", "", *repeatability(plan_rows), ""]
        plot(summary, r / "planning.png")

    for name, label in (("task.csv", "KDL (repository default)"), ("task_analytic.csv", "analytic IK")):
        task_rows = load(r / name)
        if task_rows:
            out += [f"## Pick-and-place (M13) — {label}", "", *task_table(task_rows), ""]
    for name, title in (("harness_validation.md", "Harness validation (M15)"), ("model.md", "Model (M14)"),
                        ("manipulability.md", "Failures vs manipulability (M16)")):
        if (r / name).exists():
            out += [f"## {title}", "", (r / name).read_text().strip(), ""]
    (r / "summary.md").write_text("\n".join(out) + "\n")
    print(f"wrote {r / 'summary.md'}")


if __name__ == "__main__":
    main()
