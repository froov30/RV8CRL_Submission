# RV-8CRL motion: analytic IK and planning benchmark (ROS 2 Humble, MoveIt 2)

![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)

A ROS 2 Humble project for a Mitsubishi RV-8CRL 6-axis arm with a Robotiq 2F-85 gripper, built around a closed-form inverse kinematics solver, a benchmarked MoveIt motion-planning pipeline, and a Gazebo factory cell that exercises the robot under real contact and conveyor logic.

![The factory cell in Ignition Gazebo](docs/images/gazebo_factory_cell.png)

## Table of contents

- [What this is](#what-this-is)
- [Highlights](#highlights)
- [Quickstart](#quickstart)
- [How to run each mode / scenario](#how-to-run-each-mode--scenario)
- [Simulation Gallery](#simulation-gallery)
- [Architecture](#architecture)
- [Data flow](#data-flow)
- [Repository structure](#repository-structure)
- [Results](#results)
- [Configuration](#configuration)
- [Known limitations](#known-limitations)
- [Troubleshooting](#troubleshooting)
- [Citation / acknowledgements / license](#citation--acknowledgements--license)
- [Contact](#contact)

## What this is

This project exists to make a Mitsubishi RV-8CRL workcell trustworthy enough to benchmark and run as a realistic industrial cell: the robot must solve inverse kinematics accurately, plan collision-free motions under realistic scenes, and execute pick-and-place tasks without relying on brittle default settings.

The repository does not describe a generic robot demo; it solves a concrete robotics problem for a real arm model and a production-style cell. The core method is a closed-form inverse kinematics solver for the RV-8CRL, paired with a repeatable benchmark harness that compares planners, validates path quality, and measures the effect of kinematics choice on success rate and runtime. The project also includes a Gazebo factory cell with a conveyor, photo eye, tote, and attach/detach grasp logic so the same arm can be evaluated in both mock and physically simulated execution paths.

## Highlights

- **Closed-form IK**: analytic solution for the RV-8CRL arm, backed by a benchmark against KDL and pick_ik.
- **Benchmark-first methodology**: planner results are measured in a reproducible harness; all published numbers come from committed `results/` reports.
- **Two simulation paths**: `sim:=mock` for fast planning evaluation and `sim:=gz` for real-physics Gazebo execution.
- **Factory cell**: conveyor-fed pick-and-place under realistic contact and grasp gating.
- **Full reproducibility**: `scripts/reproduce.sh`, committed `results/`, and a single workspace entry point: `./rv8crl.sh`.

## Quickstart

Prerequisites: Ubuntu 22.04 with ROS 2 Humble installed.

```bash
./scripts/bootstrap.sh                      # pinned external sources
rosdep install --from-paths . --ignore-src -y
pip3 install -r requirements.txt
./rv8crl.sh build
./rv8crl.sh test
```

Expected outcome: the workspace builds cleanly; the package test set passes; and the repo is ready to launch the mock demo or the Gazebo cell.

### Run the mock MoveIt demo

```bash
ros2 launch rv8crl_moveit_config demo.launch.py ik:=analytic
```

Then, in a second terminal:

```bash
ros2 run rv8crl_tasks pick_place --runs 5 --seed 0
```

### Run the factory cell

```bash
ros2 launch rv8crl_gazebo factory.launch.py rviz:=true run_task:=true parts:=6
./scripts/cell_cleanup.sh --force      # between runs, see below
```

### Reproduce the benchmark numbers

```bash
./scripts/reproduce.sh
./scripts/reproduce.sh --quick
```

## How to run each mode / scenario

### 1) Mock hardware demo (MoveIt + RViz)

```bash
ros2 launch rv8crl_moveit_config demo.launch.py ik:=analytic
```

This launches the robot_state_publisher, ros2_control node, controllers, MoveIt `move_group`, and RViz. The `ik` argument selects the kinematics profile: `kdl` or `analytic`.

### 2) Seeded pick-and-place against the mock path

```bash
ros2 run rv8crl_tasks pick_place --runs 20 --seed 0 --out task.csv
```

The task performs a seeded pick-and-place flow through the MoveGroup action: home → approach → grasp → lift → transfer → place → release → home. It records a per-step CSV when `--out` is supplied.

### 3) Factory cell in Ignition Gazebo

```bash
ros2 launch rv8crl_gazebo factory.launch.py rviz:=true run_task:=true parts:=6
```

This brings up the world fixed to the factory cell, a conveyor, the photo eye, the robot, and the control stack. It also optionally runs the conveyor task node once everything is up.

### 4) Benchmark and analysis commands

```bash
ros2 run rv8crl_analytic_ik bench_ik --poses 10000 --seed 0 --out ik.csv
ros2 run rv8crl_bench bench run --ik analytic -- --planners $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/configs/planners.yaml \
    --planner RRTConnect --queries $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/scenes/v1/queries.yaml --repeats 10 --out plan.csv
```

These commands run the inverse kinematics benchmark and the planning benchmark. The repository notes that all numbers quoted in the README come from a committed run under `results/`.

## Simulation Gallery

### Mock demo

![RViz on mock hardware](docs/images/rviz_mock_pick_place.png)

**Mock hardware demo.** The viewer is looking at the MoveIt planning scene and the robot in RViz while a pick-and-place run is underway.

### Factory cell overview

![The factory cell in Ignition Gazebo](docs/images/gazebo_factory_cell.png)

**Factory cell overview.** This is the full simulated cell: robot, fence, tote, photo eye, and the conveyor-based infeed/outfeed arrangement generated from the same YAML used for planning collision geometry.

### Grasp confirmation at the photo eye

![The gripper closing on a part at the photo eye](docs/images/gazebo_grasp_photo_eye.png)

**Grasp confirmation at the photo eye.** The part is between the pads, the gripper closes, and the task waits for a confirmed state before lifting.

### MoveIt planning scene in RViz

![The factory cell planning scene in RViz](docs/images/rviz_factory_cell.png)

**Planning scene and collision geometry.** Green is the geometry MoveIt is avoiding; the solid robot matches the state reported back through Gazebo controllers.

### ROS graph of the live cell

![ROS graph of the running cell](docs/images/dataflow_cell.png)

**Running ROS graph.** The graph shows how the task logic, motion pipeline, controllers, and Gazebo bridge interact during the cell run.

## Architecture

The workspace is organized around a colcon ROS 2 package set under `source/`, with everything above that acting as workspace infrastructure rather than shipped code.

| Package | What it is |
|---|---|
| `source/rv8crl_analytic_ik` | Closed-form IK library and MoveIt kinematics plugin; includes derivation tests and `bench_ik`. |
| `source/rv8crl_bench` | Scene/query generator, in-process planning benchmark, independent path validation, and result reporting. |
| `source/rv8crl_tasks` | Seeded pick-and-place and conveyor-cell task logic, both executed through `move_group`. |
| `source/rv8crl_gazebo` | Ignition Gazebo factory cell with conveyor, photo eye, tote, grasp logic, and world generation. |
| `source/rv8crl_description` | URDF for the robot and gripper, inertials, generated collision geometry, and ros2_control configuration. |
| `source/rv8crl_moveit_config` | MoveIt configuration; group definitions for arm and gripper; KDL or analytic IK profile selection. |
| `tools/` | Model, collision, and analysis generators for inertia, TCP measurement, collision meshes, and plots. |
| `scripts/` | Workspace bootstrap, benchmark reproduction, cleanup, and environment setup. |

## Data flow

```mermaid
flowchart LR
    A[Gazebo / Ignition world] -->|/joint_states| B[joint_state_filter]
    B -->|/joint_states_filtered| C[move_group]
    D[conveyor_cell task] -->|commands /conveyor_cell| C
    C -->|move_action| E[rv8crl_controller]
    E -->|joint commands| A
    A -->|/rv8crl/grasp/state| D
    F[robot_state_publisher] -->|robot_description| C
    G[ros_gz_bridge] -->|sim topics / services| A
    D -->|grasp / release| G
```

Step by step, the cell starts in Gazebo, publishes joint state updates, and filters the mimic-joint noise before MoveIt sees them. The task node drives the conveyor and grasp sequence, requests motion through `move_group`, and the controller inside the simulation executes the resulting trajectory back into the world. The grasp state is only accepted when the part is really between the pads and the gripper is really closed, which prevents false-positive attaches during the pick task.

## Repository structure

```text
.
├── VERSION                  workspace version; ./rv8crl.sh version checks the packages agree
├── rv8crl.sh                one entry point: build, test, demo, cell, task, reproduce, figures, clean
├── pyproject.toml           pytest configuration for running the tests without colcon
├── CONTRIBUTING.md          repository rules and enforcement rationale
├── source/                  ROS 2 packages, one directory each
├── scripts/                 bootstrap, reproduce, env snapshot, cleanup, and cell helpers
├── tools/                   model generators, collision meshes, TCP measurement, graphs, changelogs
├── docs/                    methodology, limitations, IK derivation, truth table, images
├── docker/                  container used to reproduce the benchmark environment
├── results/                 committed measurement runs; every number in this README comes from here
├── external/                pinned upstream sources, fetched by scripts/bootstrap.sh
├── rv8crl.repos             pinned ROS package sources (Mitsubishi and Robotiq dependencies)
├── LICENSE                  Apache License 2.0
├── NOTICE                   upstream notice for derived sources
└── README.md
```

## Results

All numbers below come from `results/2026-09-15_841df24/summary.md`. They were measured on a 4-core laptop, mock hardware, seed 0.

### Decision

**Decision.** For this cell I would ship **RRTConnect with MoveIt's motion-check and resampling defaults tightened (`+fine`) and the closed-form IK**.
- On pose goals it succeeds in 82.9 % [80.9, 84.7] of plans, and 3 of 1,500 returned paths are in collision. The repository defaults give 69.1 % and 426.
- The runner-up, PRM\* (defaults), lost on the hard tier (28.0 % vs 49.0 %) and on median planning time (2.006 s vs 0.347 s), because an anytime planner always spends the full timeout. PRM\* was not run with tightened checks.
- The price of `+fine` is time: the p95 over successful plans rises from 0.142 s to 1.642 s.
- The closed-form IK does not change planning success for the sampling planners. It is chosen for its own numbers: 100 % solve rate at 3.0 µs, and 50/50 pick-and-place runs.

### Inverse kinematics: 10,000 random reachable poses

| Solver | Solve rate % | p50 (µs) | p99 (µs) | Max position error (m) |
|---|---|---|---|---|
| **closed form (this repo)** | **100.00** | **3.0** | **5.7** | 7.22e-16 |
| KDL, 5 ms (MoveIt default) | 85.49 | 474.0 | 4955.2 | 1.00e-05 |
| KDL, 50 ms | 99.21 | 659.1 | 24122.1 | 9.96e-06 |
| pick_ik, tight tolerances, 50 ms | 73.99 | 14894.5 | 50415.9 | 1.00e-05 |
| pick_ik, defaults, 50 ms | 16.63 | 6306.5 | 31415.9 | 9.99e-05 |

**Completeness.** The closed-form solver returns 0.9984 of the distinct solutions found by 200-seed multi-start KDL and pick_ik (500 poses). A solver that returns one solution per call covers 0.1621 of them. The one uncovered pose lies on the wrist singularity, where the solutions form a continuum.

### Planning: 150 queries × 10 repeats, 2 s timeout, joint goals

Every returned trajectory is re-checked at 0.5° joint steps. "Success" means the planner succeeded, the path is collision-free and the goal is reached.

| Planner | easy % | medium % | hard % | all % [95% CI] | p50 time (s, failures = timeout) |
|---|---|---|---|---|---|
| **RRTConnect+fine** | 100.0 | 99.8 | 46.0 | **81.9 [79.9, 83.8]** | 0.420 |
| RRTConnect | 100.0 | 64.4 | 27.8 | 64.1 [61.6, 66.5] | 0.039 |
| PRM\* | 100.0 | 61.8 | 23.4 | 61.7 [59.2, 64.2] | 2.006 |
| RRT\* | 100.0 | 57.8 | 14.2 | 57.3 [54.8, 59.8] | 2.002 |
| BiTRRT | 100.0 | 45.4 | 20.0 | 55.1 [52.6, 57.6] | 0.055 |
| CHOMP | 100.0 | 0.0 | 14.0 | 38.0 [35.6, 40.5] | 2.000 |
| Pilz PTP | 94.0 | 0.0 | 14.0 | 36.0 [33.6, 38.5] | 2.000 |
| BiTRRT+fine | 0.0 | 0.0 | 0.0 | 0.0 [0.0, 0.3] | 2.000 |

- **MoveIt's defaults return colliding paths.**
  - With `longest_valid_segment_fraction` `0.01` and `0.1 s` resampling, 511 of RRTConnect's 1,500 plans were reported as successful but collide. Checking motions at `0.0005` and resampling at `5 ms` leaves 4.
  - [methodology](docs/methodology.md#ablation-moveits-path-check-and-resampling-defaults-fine) has the pilot that isolated both settings.
- **BiTRRT cannot use the tightened check.** OMPL's BiTRRT only tries to connect its two trees within 10 valid-segment lengths, so at `0.0005` the trees never connect.
- **Harness validation.** On the same queries, `moveit_run_benchmark` agrees with this harness on planner-reported success within 0.3 pp (98.1 % vs 98.4 %).

### Pose goals: does the IK solver change planning success?

| Planner | KDL (5 ms) | closed form |
|---|---|---|
| RRTConnect | 70.2 [67.8, 72.5] | 69.1 [66.7, 71.4] |
| PRM\* | 67.1 [64.6, 69.4] | 66.3 [63.9, 68.7] |
| RRT\* | 62.1 [59.6, 64.5] | 62.3 [59.8, 64.7] |
| BiTRRT | 60.5 [58.0, 63.0] | 61.4 [58.9, 63.8] |
| Pilz PTP | 46.4 [43.9, 48.9] | 52.0 [49.5, 54.5] |

- **Sampling planners: no.** The likely reason: OMPL keeps sampling goal states through the plugin for the whole timeout, so KDL's 85 % per-call solve rate is enough.
- **Pilz PTP: yes.** It calls IK once per request: KDL returned `NO_IK_SOLUTION` for 104 of 1,500 requests, the closed form for none.

### Pick-and-place: 50 seeded object poses, mock hardware

| IK | Success % [95% CI] | Cycle time mean / p95 (s) |
|---|---|---|
| KDL | 98.0 [89.5, 99.6] | 3.73 / 5.54 |
| closed form | 100.0 [92.9, 100.0] | 4.01 / 4.64 |

The KDL failure was a Pilz LIN `place` motion.

**Singularities (M16).** The failure rate tracks query tier, not goal manipulability. In this query set only 2 goals lie within 5° of the wrist singularity, and none of their plans failed ([analysis](results/2026-09-15_841df24/manipulability.md)).

**Collision geometry (M12).** Triangle count is not what makes collision checks expensive; the number of collision objects is ([study](results/2026-09-15_a30728f_collision/collision_ablation.md)).

| Arm collision geometry | Triangles | Validity check p50 (µs) | RRTConnect success, 150 plans |
|---|---|---|---|
| Original CAD meshes | 440,074 | 13.8 | 71.3 % |
| One convex hull per link | 21,566 | 13.2 | 68.0 % |
| Hulls + CoACD parts (current) | 29,004 | 26.5 | 72.0 % |

The CoACD decomposition splits the 7 arm links into 23 convex parts, and each validity check costs about 2× as much as with one object per link. With 150 plans, the success rates cannot be told apart.

![success vs p95 planning time of successful plans](results/2026-09-15_841df24/planning.png)

## Configuration

Key runtime parameters and what they do:

- `sim:=mock` — mock hardware path using `mock_components/GenericSystem` for planning-only evaluation.
- `sim:=gz` — Gazebo path using real physics, contact, and controller tracking in the factory cell.
- `ik:=analytic` or `ik:=kdl` — selects the kinematics profile used by MoveIt during demo and cell runs.
- `run_task:=true` — starts the conveyor task once the plant is up and controllers are active.
- `parts:=N` — number of parts the conveyor task will process in the Gazebo cell.
- `seed:=N` — generates seeded part placement and deterministic task conditions.
- `allowed_planning_time` / timeout = `2.0 s` — used in the benchmark; this is the same value used in the repeatable planning sweep.
- `longest_valid_segment_fraction` and `resample_dt` — tightened to `0.0005` and `5 ms` in the `+fine` configuration; the repository found these settings reduce colliding paths.

## Known limitations

- There is no physical RV-8CRL hardware in the repository; all committed benchmark numbers are measured on the mock path.
- The Gazebo cell uses real physics but does not include a true perception pipeline: part poses come from Gazebo ground-truth pose feeds.
- The factory cell represents a specific shelf-and-conveyor environment; the benchmark does not transfer directly to other cells without rerunning.
- Some model values are approximations rather than manufacturer datasheet values; joint acceleration limits are derived, and the Gazebo effort model is not a direct motor specification.
- The benchmark chooses a small set of synthetic scenes and a fixed planning timeout. Results are valid for this benchmark; they are not universal robot performance guarantees.
- A single tote slot is not reachable via an unconstrained straight Cartesian line; this is a built-in limitation of that geometry, not a flaky planning failure.

## Troubleshooting

- If a previous Gazebo run leaves processes behind, use:

```bash
./scripts/cell_cleanup.sh --force
```

- If `move_group` logs no joint states or no controllers, the usual cause is a missing Gazebo controller stack or an orphaned simulator process. The repository notes that `ign gazebo` can leave a process alive unless it is cleaned up explicitly.
- If the joint-state stream is rejected, check the filtered stream and rename the mimic followers generated by Ignition: the project filters `/joint_states` before MoveIt consumes them.
- For repeated task failures, confirm the proper launch order: robot spawned → Gazebo ready → controllers active → MoveIt → task node.

## Citation / acknowledgements / license

The kinematic description is derived from Mitsubishi Electric's `melfa_ros2_driver`, and the gripper is based on PickNik's `ros2_robotiq_gripper`. Those upstream sources are pinned through `rv8crl.repos` and documented in `NOTICE`.

This repository is licensed under the Apache License 2.0. See [LICENSE](LICENSE) for the full text.

## Contact

For repository updates and questions, contact the project owner on GitHub: `@froov30`.

GitHub: https://github.com/froov30

---

This README stays anchored to the repository contents: commands, package names, numbers, and limitations are all drawn from the project files, the launch entry points, and the committed results under `results/`.
