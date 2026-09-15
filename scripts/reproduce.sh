#!/usr/bin/env bash
# Regenerate every number in results/: model checks, IK benchmark, pick-and-place, planning sweep, harness
# validation, report. Usage: scripts/reproduce.sh [--quick] [--jobs N]
#   --quick   ~10% of the work (smoke-level numbers, not for the README)
#   --jobs N  parallel run_bench processes (default 4 = physical cores of the reference laptop)
set -eo pipefail
cd "$(dirname "$0")/.."
QUICK=0; JOBS=4
while [ $# -gt 0 ]; do
  case "$1" in
    --quick) QUICK=1 ;;
    --jobs) JOBS="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done

source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}

SHA=$(git rev-parse --short HEAD)
SUFFIX=""; [ $QUICK = 1 ] && SUFFIX=_quick || true
RUN=results/$(date +%Y-%m-%d)_${SHA}${SUFFIX}
mkdir -p "$RUN/raw"
echo "results -> $RUN"
scripts/env_snapshot.sh "$RUN/env.json"
python3 - "$RUN/env.json" "$QUICK" "$JOBS" <<'PY'
import json, sys
path, quick, jobs = sys.argv[1], sys.argv[2] == "1", int(sys.argv[3])
env = json.load(open(path)); env.update(quick=quick, parallel_run_bench_jobs=jobs)
json.dump(env, open(path, "w"), indent=1, sort_keys=True)
PY

if [ $QUICK = 1 ]; then POSES=1000; COMPLETENESS=50; TASK_RUNS=10; LIMIT="--limit 15"; REPEATS=3; M15_SCENES="--scenes 5"
else POSES=10000; COMPLETENESS=500; TASK_RUNS=50; LIMIT=""; REPEATS=10; M15_SCENES=""; fi

echo "== M14 model"
colcon test --packages-select rv8crl_description --return-code-on-test-failure > "$RUN/raw/model_tests.log" 2>&1
python3 - "$RUN" <<'PY'
import csv, re, sys, yaml
run = sys.argv[1]
inertials = yaml.safe_load(open("rv8crl_description/config/inertials.yaml"))
rows = list(csv.DictReader(open("results/model/collision_meshes.csv")))
log = open(f"{run}/raw/model_tests.log").read()
passed = re.findall(r"(\d+) passed", log)
total = sum(l["mass"] for l in inertials["links"].values())
lines = ["| Check | Value |", "|---|---|",
         f"| Arm mass (sum of links) | {total:.2f} kg (datasheet {inertials['arm_mass_kg']} kg, error {100 * (total / inertials['arm_mass_kg'] - 1):+.2f} %) |",
         f"| Model tests (test_model.py) | {passed[-1] if passed else '?'} passed |",
         f"| Arm collision triangles | {sum(int(r['collision_triangles']) for r in rows):,} (visual meshes: {sum(int(r['visual_triangles']) for r in rows):,}) |",
         f"| Visual surface covered by collision parts (min over links, 2 mm) | {100 * min(float(r['surface_coverage_2mm']) for r in rows):.2f} % |",
         "| Baseline (original repository) | 1.60 kg total, identical cylinder inertias, 440,074 collision triangles |"]
open(f"{run}/model.md", "w").write("\n".join(lines) + "\n")
PY

echo "== M1-M3 IK solve rate / latency / accuracy"
ros2 run rv8crl_analytic_ik bench_ik --poses $POSES --seed 0 --out "$RUN/ik.csv" 2>/dev/null | tee "$RUN/raw/ik_summary.txt"
echo "== M4 IK completeness"
ros2 run rv8crl_analytic_ik bench_ik --completeness $COMPLETENESS --seed 0 --out "$RUN/ik_completeness.csv" 2>/dev/null | tee "$RUN/raw/ik_completeness.txt" || true

echo "== M13 pick-and-place"
for IK in kdl analytic; do
  OUT=$([ $IK = kdl ] && echo task.csv || echo task_analytic.csv)
  launch_test rv8crl_tasks/test/test_pick_place_launch.py runs:=$TASK_RUNS seed:=0 ik:=$IK out:=$PWD/$RUN/$OUT \
    > "$RUN/raw/task_$IK.log" 2>&1 || true
  grep -h "pick_place:" "$RUN/raw/task_$IK.log" | tail -1
done

echo "== M5-M11 planning sweep ($JOBS parallel jobs)"
QUERIES=$(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/scenes/v1/queries.yaml
PLANNERS=$(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/configs/planners.yaml
JOBLIST="$RUN/raw/jobs.txt"; : > "$JOBLIST"
# One line per job: <label> <planner> <goal> <ik> [bench --set overrides...]
python3 - "$PLANNERS" >> "$JOBLIST" <<'PY'
import sys, yaml
for p in yaml.safe_load(open(sys.argv[1]))["planners"]:
    if "joint" in p["goals"]:
        print(p["name"], p["name"], "joint", "kdl")
    if "pose" in p["goals"]:
        print(p["name"], p["name"], "pose", "kdl")
        print(p["name"], p["name"], "pose", "analytic")
# Ablation: MoveIt defaults check OMPL motions at 1 % of the joint-space extent (~9.6 deg) and resample the
# time-parameterised trajectory at 0.1 s; "+fine" checks at ~0.5 deg (the validator's resolution) and resamples at 5 ms.
fine = "--set ompl.arm.longest_valid_segment_fraction=0.0005 --set ompl.resample_dt=0.005"
print("RRTConnect+fine RRTConnect joint kdl", fine)
print("RRTConnect+fine RRTConnect pose analytic", fine)
print("BiTRRT+fine BiTRRT joint kdl", fine)
PY
export RUN QUERIES PLANNERS LIMIT REPEATS
xargs -P "$JOBS" -L 1 bash -c '
  label=$0; planner=$1; goal=$2; ik=$3; shift 4
  ros2 run rv8crl_bench bench run --ik $ik "$@" -- --planners "$PLANNERS" --planner $planner --goal $goal \
    --label "$label" --queries "$QUERIES" $LIMIT --repeats $REPEATS --seed 0 \
    --out "$RUN/plan_${label}_${goal}_${ik}.csv" > "$RUN/raw/plan_${label}_${goal}_${ik}.log" 2>&1
  grep -h "successful plans" "$RUN/raw/plan_${label}_${goal}_${ik}.log" | sed "s/^/[$label] /"' < "$JOBLIST"

echo "== M15 harness validation"
ros2 run rv8crl_bench compare_moveit_benchmarks.py --plan-csv "$RUN/plan_RRTConnect_joint_kdl.csv" \
  --repeats $REPEATS $M15_SCENES --out "$RUN" > "$RUN/raw/harness_validation.log" 2>&1 || true
tail -3 "$RUN/raw/harness_validation.log"

echo "== report"
python3 rv8crl_bench/report/make_report.py --results "$RUN"
echo "done: $RUN/summary.md"
