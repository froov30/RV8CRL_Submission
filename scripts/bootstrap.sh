#!/usr/bin/env bash
# Import pinned external sources and mark the packages this project does not use.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p external
vcs import --skip-existing external < rv8crl.repos
for pkg in robotiq_driver robotiq_controllers robotiq_hardware_tests; do
  touch "external/ros2_robotiq_gripper/${pkg}/COLCON_IGNORE"
done
