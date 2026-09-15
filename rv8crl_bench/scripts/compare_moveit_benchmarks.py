#!/usr/bin/env python3
"""Harness validation (M15): plan the same 150 joint-goal queries with MoveIt's moveit_run_benchmark.

  ros2 run rv8crl_bench compare_moveit_benchmarks.py --plan-csv results/<run>/plan_RRTConnect.csv \
      --repeats 10 --out results/<run>

Needs the patched moveit_ros_benchmarks built by scripts/prepare_moveit_benchmarks.sh (Humble 2.5.9 cannot load
planner names from its configuration).

Steps: export scenes + queries to a sqlite warehouse (export_warehouse), run moveit_run_benchmark once per
scene with the same planner config and timeout, parse its logs, and compare success rates with run_bench.

Like-for-like check (pass if within 5 percentage points): planner-reported success, ours vs MoveIt's
"solved". Also reported: MoveIt's "solved and correct" vs our independently re-validated success.
"""
import argparse
import csv
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rv8crl_moveit_config import moveit_config

PLUGIN = "warehouse_ros_sqlite::DatabaseConnection"


def params_file(params):
    handle = tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="rv8crl_m15_", delete=False)
    yaml.safe_dump({"/**": {"ros__parameters": params}}, handle)
    handle.close()
    return handle.name


def parse_log(path):
    """Yield (query_name, {property: value}) per run from a MoveIt benchmark .log file."""
    lines = path.read_text().splitlines()
    query = None
    i = 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("Experiment "):
            query = line[len("Experiment "):].strip()
        m = re.match(r"^(\d+) properties for each run$", line)
        if m:
            names = [lines[i + 1 + k].rsplit(" ", 1)[0] for k in range(int(m.group(1)))]
            i += 1 + int(m.group(1))
            runs = int(re.match(r"^(\d+) runs$", lines[i]).group(1))
            for r in range(runs):
                values = [v.strip() for v in lines[i + 1 + r].split(";")]
                yield query, dict(zip(names, values))
            i += runs
        i += 1


def wilson(k, n, z=1.96):
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return c - h, c + h


def main():
    share = Path(get_package_share_directory("rv8crl_bench"))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan-csv", type=Path, required=True, help="run_bench CSV containing RRTConnect joint goals")
    ap.add_argument("--queries", type=Path, default=share / "scenes" / "v1" / "queries.yaml")
    ap.add_argument("--planner", default="RRTConnect")
    ap.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    ap.add_argument("--repeats", type=int, default=10)
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--scenes", type=int, default=0, help="only the first N scenes (quick check)")
    args = ap.parse_args()

    # Must be the patched build from scripts/prepare_moveit_benchmarks.sh (overlay), not /opt/ros/humble.
    benchmark_exe = os.path.join(get_package_prefix("moveit_ros_benchmarks"), "lib", "moveit_ros_benchmarks",
                                 "moveit_run_benchmark")
    if benchmark_exe.startswith("/opt/ros"):
        raise SystemExit("moveit_ros_benchmarks resolves to /opt/ros (unpatched); run scripts/prepare_moveit_benchmarks.sh and rebuild")
    work = Path(tempfile.mkdtemp(prefix="rv8crl_m15_"))
    db = work / "bench.sqlite"
    subprocess.run(["ros2", "run", "rv8crl_bench", "bench", "export", "--", "--queries", str(args.queries),
                    "--ros-args", "-p", f"warehouse_plugin:={PLUGIN}", "-p", f"warehouse_host:={db}"],
                   check=True, stdout=subprocess.DEVNULL)

    queries = yaml.safe_load(args.queries.read_text())["queries"]
    scenes = sorted({q["scene"] for q in queries})
    if args.scenes:
        scenes = scenes[:args.scenes]
    base = moveit_config(ik="kdl").to_dict()
    logs = work / "logs"
    for scene in scenes:
        params = dict(base)
        params["warehouse_plugin"] = PLUGIN
        params["benchmark_config"] = {
            "warehouse": {"host": str(db), "port": 0, "scene_name": scene},
            "parameters": {"name": scene, "runs": args.repeats, "group": "arm", "timeout": args.timeout,
                           "output_directory": str(logs) + "/", "queries": "scene_.*", "start_states": ""},
            "planning_pipelines": {"pipelines": ["p1"], "p1": {"name": "ompl", "planners": [args.planner_id]}},
        }
        pf = params_file(params)
        expected = sum(1 for q in queries if q["scene"] == scene)
        # moveit_run_benchmark spins forever after finishing (RunBenchmark.cpp ends in rclcpp::spin), so stop
        # it once it has saved one log per query, or when it reports failure.
        proc = subprocess.Popen([benchmark_exe, "--ros-args", "--params-file", pf],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        saved, tail = 0, []
        for line in proc.stdout:
            tail = (tail + [line])[-40:]
            saved += "Benchmark results saved to" in line
            if saved == expected or "Failed to run all benchmarks" in line:
                break
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        os.unlink(pf)
        if saved != expected:
            print("".join(tail))
            raise SystemExit(f"moveit_run_benchmark saved {saved}/{expected} logs for {scene}")
        print(f"{scene}: done", flush=True)

    theirs = defaultdict(lambda: {"n": 0, "solved": 0, "correct": 0})
    for log in sorted(logs.glob("*.log")):
        for query, run in parse_log(log):
            q = theirs[query]
            q["n"] += 1
            solved = run.get("solved", "0") in ("1", "true")
            q["solved"] += solved
            q["correct"] += solved and run.get("final_path_correct", "false") in ("1", "true")
    ours = [r for r in csv.DictReader(args.plan_csv.open())
            if r["planner"] == args.planner and r["goal_type"] == "joint" and r["scene"] in scenes]
    if not ours or not theirs:
        raise SystemExit("no data to compare")

    n_t = sum(v["n"] for v in theirs.values())
    solved_t = sum(v["solved"] for v in theirs.values())
    correct_t = sum(v["correct"] for v in theirs.values())
    n_o = len(ours)
    planner_o = sum(r["planner_success"] == "1" for r in ours)
    success_o = sum(r["success"] == "1" for r in ours)
    diff_pp = 100 * abs(planner_o / n_o - solved_t / n_t)
    args.out.mkdir(parents=True, exist_ok=True)
    rows = [
        ("run_bench planner-reported success", planner_o, n_o),
        ("moveit_run_benchmark solved", solved_t, n_t),
        ("run_bench success (independent dense re-validation)", success_o, n_o),
        ("moveit_run_benchmark solved and correct", correct_t, n_t),
    ]
    lines = [f"{args.planner}, joint goals, {len(scenes)} scenes, {args.repeats} repeats, timeout {args.timeout} s.", "",
             "| Measurement | Successes | Runs | Rate % [95% CI] |", "|---|---|---|---|"]
    for name, k, n in rows:
        lo, hi = wilson(k, n)
        lines.append(f"| {name} | {k} | {n} | {100 * k / n:.1f} [{100 * lo:.1f}, {100 * hi:.1f}] |")
    verdict = "PASS" if diff_pp <= 5.0 else "FAIL"
    lines += ["", f"|planner-reported success (ours) − solved (MoveIt)| = **{diff_pp:.1f} pp** → {verdict} (threshold 5 pp).", "",
              "MoveIt's `final_path_correct` checks only the returned waypoints, yet it rejects far more paths than "
              "run_bench's 0.5° dense re-validation, and it gives different verdicts for near-identical paths. The "
              "cause was not found (checked: whole-state joint bounds give the same run_bench result), so the "
              "like-for-like metric is planner-reported success."]
    (args.out / "harness_validation.md").write_text("\n".join(lines) + "\n")
    with (args.out / "harness_validation.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["measurement", "successes", "runs"])
        w.writerows(rows)
    shutil.copytree(logs, args.out / "raw" / "moveit_benchmark_logs", dirs_exist_ok=True)
    print("\n".join(lines))
    raise SystemExit(0 if verdict == "PASS" else 1)


if __name__ == "__main__":
    main()
