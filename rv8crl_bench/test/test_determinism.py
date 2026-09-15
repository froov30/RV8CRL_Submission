"""The benchmark is reproducible: two identical smoke runs give identical results apart from timing.

Scope: joint-space goals. For pose goals MoveIt samples goal states on a background thread
(ompl::base::GoalLazySamples in ompl_interface::ConstrainedGoalSampler), so the random stream a planner sees
depends on thread timing; those runs are repeatable only statistically (see docs/methodology.md).
"""
import csv
import hashlib
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory("rv8crl_bench"))
TIMING_COLUMNS = {"plan_time_s"}


def run(out: Path):
    subprocess.run(
        ["ros2", "run", "rv8crl_bench", "bench", "run", "--ik", "kdl", "--",
         "--planners", str(SHARE / "configs" / "smoke.yaml"),
         "--queries", str(SHARE / "scenes" / "v1" / "queries.yaml"),
         "--limit", "10", "--repeats", "2", "--seed", "0", "--goal", "joint", "--out", str(out)],
        check=True, timeout=600, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rows = list(csv.DictReader(out.open()))
    stripped = [{k: v for k, v in row.items() if k not in TIMING_COLUMNS} for row in rows]
    return hashlib.sha256(repr(stripped).encode()).hexdigest(), rows


def test_two_runs_are_identical_except_timing(tmp_path):
    first, rows = run(tmp_path / "a.csv")
    second, _ = run(tmp_path / "b.csv")
    assert len(rows) == 20
    assert any(row["success"] == "1" for row in rows)
    assert first == second
