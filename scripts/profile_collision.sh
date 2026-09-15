#!/usr/bin/env bash
# Collision-geometry cost study (metric M12): the same checks and plans with three arm collision geometries.
#   generated  hulls / CoACD parts used by the repository (tools/make_collision_meshes.py)
#   hull       one convex hull per link (tools/make_collision_meshes.py --single-hull)
#   visual     the CAD meshes, as the original repository used for collision
# For each: cost of one state validity check (collision_cost, 2,000 states x 50 scenes) and RRTConnect on the
# first N joint-goal queries x R repeats. Runs one process at a time so timings do not compete.
# Usage: scripts/profile_collision.sh [--queries 50] [--repeats 3] [--states 2000]
# Writes results/<date>_<sha>_collision/{env.json, collision_cost_*.csv, plan_*.csv, collision_ablation.md}.
set -eo pipefail
cd "$(dirname "$0")/.."
QUERIES=50; REPEATS=3; STATES=2000
while [ $# -gt 0 ]; do
  case "$1" in
    --queries) QUERIES="$2"; shift ;;
    --repeats) REPEATS="$2"; shift ;;
    --states) STATES="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done

source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}

RUN=results/$(date +%Y-%m-%d)_$(git rev-parse --short HEAD)_collision
mkdir -p "$RUN/raw"
scripts/env_snapshot.sh "$RUN/env.json"
SHARE=$(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench
for set in generated hull visual; do
  echo "== $set: validity-check cost"
  ros2 run rv8crl_bench bench collision --collision $set -- --queries "$SHARE/scenes/v1/queries.yaml" \
    --states "$STATES" --seed 0 --label $set --out "$RUN/collision_cost_$set.csv" > "$RUN/raw/collision_cost_$set.log" 2>&1
  tail -1 "$RUN/raw/collision_cost_$set.log"
  echo "== $set: RRTConnect, $QUERIES joint-goal queries x $REPEATS"
  ros2 run rv8crl_bench bench run --collision $set -- --planners "$SHARE/configs/planners.yaml" --planner RRTConnect \
    --goal joint --label "RRTConnect-$set" --queries "$SHARE/scenes/v1/queries.yaml" --limit "$QUERIES" \
    --repeats "$REPEATS" --seed 0 --out "$RUN/plan_$set.csv" > "$RUN/raw/plan_$set.log" 2>&1
  grep -h "successful plans" "$RUN/raw/plan_$set.log" || true
done

python3 - "$RUN" <<'PY'
import csv, statistics, sys
from pathlib import Path
run = Path(sys.argv[1])
model = Path("results/model")
tris = {"generated": sum(int(r["collision_triangles"]) for r in csv.DictReader(open(model / "collision_meshes.csv"))),
        "hull": sum(int(r["collision_triangles"]) for r in csv.DictReader(open(model / "collision_hull_meshes.csv"))),
        "visual": sum(int(r["visual_triangles"]) for r in csv.DictReader(open(model / "collision_meshes.csv")))}
lines = ["# Collision-geometry cost (M12)", "",
         "Arm links only; the gripper geometry is the same in all three. Validity check = joint bounds + self collision "
         "(SRDF ACM) + world, in the 50 benchmark scenes. The self-collision matrix was sampled with the generated "
         "geometry and is used unchanged for all three.", "",
         "| Geometry | Arm collision triangles | Check mean (µs) | Check p50 (µs) | Check p95 (µs) | Valid states % "
         "| RRTConnect success % | Planning time p50 (s, failures = timeout) | Plans | Returned path invalid |",
         "|---|---|---|---|---|---|---|---|---|---|"]
for name in ("generated", "hull", "visual"):
    cost = next(csv.DictReader(open(run / f"collision_cost_{name}.csv")))
    rows = list(csv.DictReader(open(run / f"plan_{name}.csv")))
    times = sorted(float(r["plan_time_s"]) if r["success"] == "1" else 2.0 for r in rows)
    lines.append(f"| {name} | {tris[name]:,} | {float(cost['mean_us']):.1f} | {float(cost['p50_us']):.1f} | "
                 f"{float(cost['p95_us']):.1f} | {100 * float(cost['valid_fraction']):.1f} | "
                 f"{100 * sum(r['success'] == '1' for r in rows) / len(rows):.1f} | {statistics.median(times):.3f} | "
                 f"{len(rows)} | {sum(r['planner_success'] == '1' and r['path_valid'] != '1' for r in rows)} |")
(run / "collision_ablation.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
PY
