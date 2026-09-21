# RV-8CRL motion: analytic IK and planning benchmark (ROS 2 Humble, MoveIt 2)

Closed-form inverse kinematics and a seeded, headless motion-planning benchmark for the Mitsubishi
RV-8CRL 6-axis arm with a Robotiq 2F-85 gripper, plus a factory cell that runs the arm under real
physics. Two simulation paths: `sim:=mock` (`mock_components/GenericSystem`, what every committed
benchmark number was measured on) and `sim:=gz` (Ignition Gazebo Fortress, what the cell runs on).

![The factory cell in Ignition Gazebo](docs/images/gazebo_factory_cell.png)

*Parts arrive on the infeed conveyor, stop at the photo eye, and are picked into the outfeed tote.
Nothing here is a downloaded model: the world is generated from one description,
[`source/rv8crl_gazebo/config/factory_cell.yaml`](source/rv8crl_gazebo/config/factory_cell.yaml), which also generates
the collision objects MoveIt plans against.*

<!-- RESULTS -->
**Decision.** For this cell I would ship **RRTConnect with MoveIt's motion-check and resampling defaults
tightened (`+fine`) and the closed-form IK**.
- On pose goals it succeeds in 82.9 % [80.9, 84.7] of plans, and 3 of 1,500 returned paths are in collision. The
  repository defaults give 69.1 % and 426.
- The runner-up, PRM\* (defaults), lost on the hard tier (28.0 % vs 49.0 %) and on median planning time
  (2.006 s vs 0.347 s), because an anytime planner always spends the full timeout. PRM\* was not run with
  tightened checks.
- The price of `+fine` is time: the p95 over successful plans rises from 0.142 s to 1.642 s.
- The closed-form IK does not change planning success for the sampling planners. It is chosen for its own
  numbers: 100 % solve rate at 3.0 µs, and 50/50 pick-and-place runs.

All numbers below come from [results/2026-09-15_841df24/summary.md](results/2026-09-15_841df24/summary.md).
They were measured on a 4-core laptop, mock hardware, seed 0.

### Inverse kinematics: 10,000 random reachable poses

| Solver | Solve rate % | p50 (µs) | p99 (µs) | Max position error (m) |
|---|---|---|---|---|
| **closed form (this repo)** | **100.00** | **3.0** | **5.7** | 7.22e-16 |
| KDL, 5 ms (MoveIt default) | 85.49 | 474.0 | 4955.2 | 1.00e-05 |
| KDL, 50 ms | 99.21 | 659.1 | 24122.1 | 9.96e-06 |
| pick_ik, tight tolerances, 50 ms | 73.99 | 14894.5 | 50415.9 | 1.00e-05 |
| pick_ik, defaults, 50 ms | 16.63 | 6306.5 | 31415.6 | 9.99e-05 |

**Completeness.** The closed-form solver returns 0.9984 of the distinct solutions found by 200-seed
multi-start KDL and pick_ik (500 poses). A solver that returns one solution per call covers 0.1621 of them.
The one uncovered pose lies on the wrist singularity, where the solutions form a continuum.

### Planning: 150 queries × 10 repeats, 2 s timeout, joint goals

Every returned trajectory is re-checked at 0.5° joint steps. "Success" means the planner succeeded, the path
is collision-free and the goal is reached.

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
  - With `longest_valid_segment_fraction` `0.01` and `0.1 s` resampling, 511 of RRTConnect's 1,500 plans were
    reported as successful but collide. Checking motions at `0.0005` and resampling at `5 ms` leaves 4.
  - [methodology](docs/methodology.md#ablation-moveits-path-check-and-resampling-defaults-fine) has the pilot
    that isolated both settings.
- **BiTRRT cannot use the tightened check.** OMPL's BiTRRT only tries to connect its two trees within 10
  valid-segment lengths, so at `0.0005` the trees never connect.
- **Harness validation.** On the same queries, `moveit_run_benchmark` agrees with this harness on
  planner-reported success within 0.3 pp (98.1 % vs 98.4 %).

### Pose goals: does the IK solver change planning success?

| Planner | KDL (5 ms) | closed form |
|---|---|---|
| RRTConnect | 70.2 [67.8, 72.5] | 69.1 [66.7, 71.4] |
| PRM\* | 67.1 [64.6, 69.4] | 66.3 [63.9, 68.7] |
| RRT\* | 62.1 [59.6, 64.5] | 62.3 [59.8, 64.7] |
| BiTRRT | 60.5 [58.0, 63.0] | 61.4 [58.9, 63.8] |
| Pilz PTP | 46.4 [43.9, 48.9] | 52.0 [49.5, 54.5] |

- **Sampling planners: no.** The likely reason: OMPL keeps sampling goal states through the plugin for the whole
  timeout, so KDL's 85 % per-call solve rate is enough.
- **Pilz PTP: yes.** It calls IK once per request: KDL returned `NO_IK_SOLUTION` for 104 of 1,500 requests,
  the closed form for none.

### Pick-and-place: 50 seeded object poses, mock hardware

| IK | Success % [95% CI] | Cycle time mean / p95 (s) |
|---|---|---|
| KDL | 98.0 [89.5, 99.6] | 3.73 / 5.54 |
| closed form | 100.0 [92.9, 100.0] | 4.01 / 4.64 |

The KDL failure was a Pilz LIN `place` motion.

**Singularities (M16).** The failure rate tracks query tier, not goal manipulability. In this query set only
2 goals lie within 5° of the wrist singularity, and none of their plans failed
([analysis](results/2026-09-15_841df24/manipulability.md)).

**Collision geometry (M12).** Triangle count is not what makes collision checks expensive; the number of
collision objects is ([study](results/2026-09-15_a30728f_collision/collision_ablation.md)).

| Arm collision geometry | Triangles | Validity check p50 (µs) | RRTConnect success, 150 plans |
|---|---|---|---|
| Original CAD meshes | 440,074 | 13.8 | 71.3 % |
| One convex hull per link | 21,566 | 13.2 | 68.0 % |
| Hulls + CoACD parts (current) | 29,004 | 26.5 | 72.0 % |

The CoACD decomposition splits the 7 arm links into 23 convex parts, and each validity check costs about 2× as much
as with one object per link. With 150 plans, the success rates cannot be told apart.

![success vs p95 planning time of successful plans](results/2026-09-15_841df24/planning.png)
<!-- /RESULTS -->

## Repository layout

The layout follows [Isaac Lab](https://github.com/isaac-sim/IsaacLab): every package lives under
`source/`, and everything above it is workspace infrastructure rather than shipped code. `colcon`
discovers packages recursively, so the nesting changes nothing about the build.

```
.
├── VERSION                  workspace version; ./rv8crl.sh version checks the packages agree
├── rv8crl.sh                one entry point: build, test, demo, cell, reproduce, clean
├── pyproject.toml           pytest configuration for running the tests without colcon
├── CONTRIBUTING.md          the rules this repository enforces, and why each one exists
├── source/                  the ROS 2 packages, one directory each (see the table below)
├── scripts/                 workspace entry points: bootstrap, reproduce, env snapshot, cell cleanup
├── tools/                   generators: model inertials, collision geometry, joint efforts, figures
├── docs/                    methodology, limitations, IK derivation, truth table, images
├── docker/                  the container the benchmark can be reproduced in
├── results/                 committed measurement runs; every number in this README comes from one
└── external/                pinned upstream sources, fetched by scripts/bootstrap.sh
```

Isaac Lab's `apps/` (Omniverse Kit experience files) and `environment.yml` (conda) have no analogue
here: this is a colcon workspace on ROS 2 Humble, where the dependency manifest is each package's
`package.xml` plus `rv8crl.repos`, resolved by `rosdep`. Nor is there a per-package
`config/extension.toml` — that file registers an Omniverse extension, and `package.xml` already does the
equivalent job for ROS. Each package does carry a generated `docs/CHANGELOG.md`, as Isaac Lab's do.

| Package | What it is |
|---|---|
| `source/rv8crl_analytic_ik` | Closed-form IK ([derivation](docs/ik_derivation.md)): core library, MoveIt kinematics plugin, tests, `bench_ik` |
| `source/rv8crl_bench` | Scene/query generator, in-process planning benchmark with independent path validation, report, harness validation against `moveit_run_benchmark` |
| `source/rv8crl_tasks` | Seeded pick-and-place and the conveyor cell, both through `move_group`, over a shared motion layer |
| `source/rv8crl_gazebo` | Factory cell in Ignition Gazebo: conveyor, photo eye, outfeed tote, grasp-attach and conveyor system plugins; world and MoveIt collision objects generated from one description |
| `source/rv8crl_description` | URDF: arm + gripper + TCP, mesh-derived inertials, generated collision geometry, `sim:=mock` or `sim:=gz` ros2_control with mimic joints, model tests |
| `source/rv8crl_moveit_config` | Groups `arm` and `gripper`; one `moveit_config()` helper used by every entry point; KDL or analytic IK profile |
| `tools/` | Model and figure generators: inertia, collision meshes, collision matrix, TCP measurement, derived joint efforts (`joint_torques.py`), ROS graph figures (`ros_graph.py`), changelogs (`make_changelogs.py`) |

The kinematic description is derived from Mitsubishi Electric's `melfa_ros2_driver`; the gripper is
PickNik's `ros2_robotiq_gripper`, pinned in `rv8crl.repos`. See [NOTICE](NOTICE). The history of how the
original project was audited and rebuilt is in the git log and [docs/truth_table.md](docs/truth_table.md).

## Build

Ubuntu 22.04, ROS 2 Humble.

```bash
./scripts/bootstrap.sh                      # pinned external sources
rosdep install --from-paths . --ignore-src -y
pip3 install -r requirements.txt
./rv8crl.sh build
./rv8crl.sh test
```

`./rv8crl.sh` is the single entry point (`build`, `test`, `demo`, `cell`, `task`, `reproduce`,
`figures`, `clean`, `version`); it sources ROS and `install/setup.bash` so you do not have to. The plain
commands still work if you prefer them:

```bash
colcon build
source install/setup.bash
colcon test --packages-select rv8crl_description rv8crl_analytic_ik rv8crl_tasks rv8crl_bench rv8crl_gazebo
```

## Run

```bash
ros2 launch rv8crl_moveit_config demo.launch.py ik:=analytic         # MoveIt + RViz on mock hardware
ros2 run rv8crl_tasks pick_place --runs 5 --seed 0                    # in a second terminal
ros2 run rv8crl_analytic_ik bench_ik --poses 10000 --seed 0 --out ik.csv
ros2 run rv8crl_bench bench run --ik analytic -- --planners $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/configs/planners.yaml \
    --planner RRTConnect --queries $(ros2 pkg prefix rv8crl_bench)/share/rv8crl_bench/scenes/v1/queries.yaml --repeats 10 --out plan.csv
```

RViz on the mock path, with a pick-and-place run in progress:

![RViz on mock hardware](docs/images/rviz_mock_pick_place.png)

### Factory cell (Ignition Gazebo)

Real physics, real contact, and a grasp that only holds when the part is really between the pads.

```bash
ros2 launch rv8crl_gazebo factory.launch.py rviz:=true run_task:=true parts:=6
./scripts/cell_cleanup.sh --force      # between runs, see below
```

![The gripper closing on a part at the photo eye](docs/images/gazebo_grasp_photo_eye.png)

*The grasp is not scripted. `rv8crl_gazebo`'s grasp plugin welds the part to the gripper with a
`DetachableJoint` only when the part is really between the pads and the knuckle is really closed, and the
task waits for that confirmation on `/rv8crl/grasp/state` before it lifts. The red line is the photo-eye
beam: the belt stops when the part crosses it, and the arm picks from a standstill.*

The same moment in RViz, which sees the planning scene rather than the simulation:

![The factory cell planning scene in RViz](docs/images/rviz_factory_cell.png)

*Green is what MoveIt is avoiding — the conveyor, the tote and the fence, generated from the same YAML as
the world. The solid robot is the state Gazebo reports back through the controllers, so if the planner's
world and the simulated world ever disagreed, it would show here.*

A six-part run places five, and the sixth fails the same way every time on this seed: the straight-line
(Pilz LIN) descent into one of the tote slots passes close enough to a wrist singularity that joint 4
would have to exceed its velocity limit, so the planner refuses the whole Cartesian path. The task
records it as a `place` failure and carries on with the next part rather than retrying. Cell figures are
not quoted in the results block above because no cell run is committed under `results/` yet — the
benchmark numbers are, and the rule here is that every number in that block comes from a committed
report.

### How it fits together

![ROS graph of the running cell](docs/images/dataflow_cell.png)

*The live ROS graph of a running cell, rendered by [`tools/ros_graph.py`](tools/ros_graph.py) from
rqt_graph's own dotcode generator — regenerate it with the cell running:*

```bash
python3 tools/ros_graph.py --out docs/images/dataflow_cell.png --mode topics --keep-leaves
```

*Read it left to right: `/conveyor_cell` drives the belt and the gripper over `/ros_gz_bridge`, asks
`/move_group` for motion through `move_action`, and `/move_group` hands trajectories to the controllers
living inside Gazebo. `/joint_states` goes through `/joint_state_filter` first — `ign_ros2_control` names
mimic followers `<joint>_mimic`, which are not in the URDF, and MoveIt rejects the whole message if it
sees one.*

The frame tree, from `ros2 run tf2_tools view_frames` against the same running cell:

![TF tree](docs/images/tf_tree.png)

`ign gazebo` is a ruby script that forks the simulation server inside itself, so `pkill -f "ign gazebo"`
matches the shell you type it in and leaves the simulator running. Orphaned stacks starve `move_group` of
joint states and turn every motion into `CONTROL_FAILED`, which reads like a bug in the cell.
`scripts/cell_cleanup.sh` kills the run and not your shell; with no arguments it only lists what it found.

## Reproduce every number

```bash
./scripts/prepare_moveit_benchmarks.sh && colcon build   # only for the harness validation (M15)
./scripts/reproduce.sh            # writes results/<date>_<sha>/summary.md
./scripts/reproduce.sh --quick    # ~10 % of the work
```

How scenes, tiers, validation and metrics are defined: [docs/methodology.md](docs/methodology.md).
What the numbers do **not** show: [docs/limitations.md](docs/limitations.md).
