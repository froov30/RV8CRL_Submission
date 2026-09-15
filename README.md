# RV-8CRL motion: analytic IK and planning benchmark (ROS 2 Humble, MoveIt 2)

Closed-form inverse kinematics and a seeded, headless motion-planning benchmark for the Mitsubishi
RV-8CRL 6-axis arm with a Robotiq 2F-85 gripper, in simulation (mock ros2_control hardware).

<!-- RESULTS -->

## What is in the repository

| Package | What it is |
|---|---|
| `rv8crl_analytic_ik` | Closed-form IK ([derivation](docs/ik_derivation.md)): core library, MoveIt kinematics plugin, tests, `bench_ik` |
| `rv8crl_bench` | Scene/query generator, in-process planning benchmark with independent path validation, report, harness validation against `moveit_run_benchmark` |
| `rv8crl_tasks` | Seeded pick-and-place through `move_group`, with a launch test |
| `rv8crl_description` | URDF: arm + gripper + TCP, mesh-derived inertials, generated collision geometry, mock ros2_control with mimic joints, model tests |
| `rv8crl_moveit_config` | Groups `arm` and `gripper`; one `moveit_config()` helper used by every entry point; KDL or analytic IK profile |
| `tools/` | Model generators: inertia, collision meshes, collision matrix, TCP measurement |

The kinematic description is derived from Mitsubishi Electric's `melfa_ros2_driver`; the gripper is
PickNik's `ros2_robotiq_gripper`, pinned in `rv8crl.repos`. See [NOTICE](NOTICE). The history of how the
original project was audited and rebuilt is in the git log and [docs/truth_table.md](docs/truth_table.md).

## Build

Ubuntu 22.04, ROS 2 Humble.

```bash
./scripts/bootstrap.sh                      # pinned external sources
rosdep install --from-paths . --ignore-src -y
pip3 install -r requirements.txt
colcon build
source install/setup.bash
colcon test --packages-select rv8crl_description rv8crl_analytic_ik rv8crl_tasks rv8crl_bench
```

Or `docker build -f docker/Dockerfile -t rv8crl .`.

## Run

```bash
ros2 launch rv8crl_moveit_config demo.launch.py ik:=analytic         # MoveIt + RViz on mock hardware
ros2 run rv8crl_tasks pick_place --runs 5 --seed 0                    # in a second terminal
ros2 run rv8crl_analytic_ik bench_ik --poses 10000 --seed 0 --out ik.csv
ros2 run rv8crl_bench bench run --ik analytic -- --planners $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/configs/planners.yaml \
    --planner RRTConnect --queries $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/scenes/v1/queries.yaml --repeats 10 --out plan.csv
```

## Reproduce every number

```bash
./scripts/prepare_moveit_benchmarks.sh && colcon build   # only for the harness validation (M15)
./scripts/reproduce.sh            # writes results/<date>_<sha>/summary.md
./scripts/reproduce.sh --quick    # ~10 % of the work
```

How scenes, tiers, validation and metrics are defined: [docs/methodology.md](docs/methodology.md).
What the numbers do **not** show: [docs/limitations.md](docs/limitations.md).
