#!/usr/bin/env bash
# Fetch moveit_ros_benchmarks 2.5.9 (the Humble release) and apply two fixes, for harness
# validation only (metric M15). Upstream (a) readPlannerConfigs() reads the planner list from the pipeline's
# ".name" parameter instead of ".planners", and (b) initialize() passes "planning_plugin" as the parameter
# namespace of PlanningPipeline, so the configured planner plugin is never found.
set -euo pipefail
cd "$(dirname "$0")/.."
dest=external/moveit2_benchmarks
if [ ! -d "$dest" ]; then
  git clone -q --depth 1 --branch 2.5.9 --filter=blob:none --sparse https://github.com/moveit/moveit2.git "$dest"
  git -C "$dest" sparse-checkout set moveit_ros/benchmarks
fi
test "$(git -C "$dest" rev-parse HEAD)" = 85dd2cf47bc97613b3e7196eb618ba6a243e8d72
if ! git -C "$dest" diff --quiet; then
  echo "patch already applied"
else
  git -C "$dest" apply "$PWD/patches/moveit_ros_benchmarks-2.5.9-fixes.patch"
fi
