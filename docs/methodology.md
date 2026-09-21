# Methodology

Every number in `README.md` comes from `results/<date>_<sha>/summary.md`, produced by one command:

```bash
./scripts/reproduce.sh            # full run (~4 h 10 min on the reference laptop, see below)
./scripts/reproduce.sh --quick    # ~10 % of the work, for checking the pipeline
```

The committed full run `results/2026-09-15_841df24` took 66 min for the model, IK, completeness and
pick-and-place stages and 3 h 02 min for the planning sweep (4 parallel jobs), harness validation,
manipulability analysis and report. Its first sweep attempt exited at once on a script bug (fixed in
`e9bcaf0`) and was resumed with `--resume … --from sweep`, as `env.json` records.

Each results folder contains `env.json` (CPU, cores, RAM, OS, every `ros-humble-*` package version, git SHA,
whether the tree was dirty, quick/full, parallel jobs), the raw CSVs and logs, and `summary.md`.

## 1. Robot model

* Kinematics and joint limits: Mitsubishi's RV-8CRL description (joint ranges and maximum speeds match the
  RV-8CRL-D specification page); Robotiq 2F-85 from `ros2_robotiq_gripper` @ `630ed383`.
* TCP `rv8crl_tcp`: midpoint of the two fingertip collision meshes with the gripper open, 0.1208 m along
  the flange z-axis (`tools/measure_tcp.py`).
* Inertia: per-link mass, COM and inertia from the meshes at uniform density, scaled so the arm totals the
  41 kg datasheet mass (`tools/mesh_inertia.py`). Only relevant to dynamics; the benchmark is kinematic.
* Collision geometry: convex hull per link, CoACD decomposition where the hull inflates volume by more than
  30 % (`tools/make_collision_meshes.py`). The collision parts cover 100 % of 10,000 points sampled on each
  visual mesh, within 2 mm.
* Self-collision matrix: 20,000 random configurations, classified Adjacent / Default / Always (≥ 95 %) /
  Never (0 hits), as MoveIt Setup Assistant does (`tools/collision_matrix.py`, per-pair rates in
  `results/model/collision_matrix.csv`).

## 2. Scenes and queries (`source/rv8crl_bench/scenes/v1`, seed 0)

`generate_scenes --seed 0 --scenes 50`, committed so the query set cannot drift:

* A 2.4 m mounting surface 2 mm below the robot base (the base–surface pair is allowed to touch).
* A shelf in front of the robot: slot width 0.175–0.215 m (open 2F-85 finger span 0.152 m + 0.02–0.06 m),
  interior height 0.18–0.26 m, depth 0.25 m, front edge 0.50–0.62 m, lateral centre ±0.25 m.
* 3–10 boxes (sides 0.04–0.12 m) or cylinders (radius 0.02–0.05 m, height 0.05–0.20 m) in the cell,
  outside the shelf footprint and not overlapping.
* Start state for every query: SRDF `home`.
* Goal proposals: a uniform joint vector within limits, a Gaussian perturbation (σ = 0.6 rad) of the start,
  or a closed-form IK solution for a TCP pose inside the slot. A proposal is kept only if it is inside the
  joint limits and collision-free (full robot, SRDF ACM, all scene objects).
* **Tier by measurement, not by proposal type:**
  * *hard* — the TCP is inside the slot, or the goal state's clearance to the scene is < 0.03 m;
  * *easy* — not hard, and the straight joint-space line from start to goal is collision-free
    (checked at 0.5° steps);
  * *medium* — everything else.
* One query per tier per scene → 150 queries, 50 per tier. A scene where a tier cannot be found within
  1,500 proposals per tier is redrawn (1 of 51 draws for v1). 43 of the 50 hard goals are inside the slot.

Each query stores both the goal joint vector and the goal TCP pose (from forward kinematics), so the same
problem can be posed as a joint goal or a pose goal.

## 3. Planning benchmark (`run_bench`)

* In-process `planning_pipeline::PlanningPipeline` with the same parameters as the demo
  (`rv8crl_moveit_config.moveit_config()`): no move_group, controllers, ROS topics or RViz.
* Planners (`configs/planners.yaml`): OMPL RRTConnect, BiTRRT, RRT\*, PRM\* (joint and pose goals),
  CHOMP (joint goals only — MoveIt 2.5 CHOMP rejects pose goals), Pilz PTP (joint and pose goals).
  BIT\* is not registered in MoveIt 2.5's `ompl_interface`; STOMP is not packaged for Humble.
* Request: timeout 2.0 s (`allowed_planning_time`; CHOMP's own `planning_time_limit` is set to the same
  value), one planning attempt (more attempts make OMPL plan on parallel threads), velocity and
  acceleration scaling 1.0, joint goals with ±1e-3 rad tolerance, pose goals with a 1 mm sphere and
  1e-3 rad orientation tolerance on `rv8crl_tcp`.
* Pose goals are run twice, with the KDL plugin (repository default, 5 ms timeout) and with the closed-form
  plugin, because OMPL and Pilz sample pose goals through the kinematics plugin. Joint goals do not use IK.
* Each (planner, goal type, IK) combination runs in its own process, all 150 queries × 10 repeats;
  `--jobs 4` processes run in parallel on the 4 physical cores of the reference laptop (recorded in
  `env.json`). Anytime planners (RRT\*, PRM\*) always use the full timeout, so their solution quality —
  but not their success — depends on how much CPU they get.

### Success and validation

The pipeline's own solution check is **disabled** for every planner; each returned trajectory is judged by
the same independent validator:

1. resample the waypoints linearly in joint space so no joint moves more than 0.5° between states;
2. every state must be within all joint bounds and collision-free (full robot including the gripper, SRDF
   ACM, all scene objects);
3. the final state must satisfy the goal constraints as requested (planners can return approximate
   solutions).

`success = planner reported success ∧ path valid ∧ goal satisfied`. The CSV keeps the three parts
separately, so "planner claimed success but the path collides" is visible (`summary.md`, *Failure causes*),
and records where along the path the first invalid state is and which pair of bodies is in contact.

### Ablation: MoveIt's path-check and resampling defaults (`+fine`)

A pilot on 30 queries × 3 repeats (RRTConnect, joint goals) found 22 of 86 "successful" plans in collision
under the validator. Two defaults explain all of them:

| Configuration | Planner-reported successes | Returned path invalid | Success |
|---|---|---|---|
| defaults (`longest_valid_segment_fraction` 0.01 ≈ 9.6°, `resample_dt` 0.1 s) | 86 | 22 | 64 |
| motion checks at 0.0005 ≈ 0.5° | 72 | 10 | 62 |
| resampling at 5 ms | 86 | 17 | 69 |
| both | 71 | **0** | 71 |

OMPL checks motions between states at a fraction of the joint-space extent, and the time-parameterisation
adapter then replaces the path with samples 0.1 s apart; at full speed the straight segments between those
samples cut through obstacles that the planned path avoided. The full sweep therefore adds
`RRTConnect+fine` (joint goals and pose goals with the closed-form IK) and `BiTRRT+fine` (joint goals) with
both settings tightened; every other configuration uses the repository defaults.

`BiTRRT+fine` solved none of its 1,500 plans, including the easy tier and with a 30 s timeout on a
3-query probe. BiTRRT only attempts to connect its two trees when they are within
`connectionRange_` of each other. In OMPL 1.7, `BiTRRT::setup()` sets that range to 10.0 times a
state-space length; the 10.0 constant is visible in the disassembly of `libompl.so.1.7.0`, and in the OMPL
source the length is `getLongestValidSegmentLength()`. The member has no setter. At fraction 0.0005 the
range is about 0.08 rad, so the trees practically never connect. A 6-query probe gave 5, 5, 4 and 0
successes at fractions 0.01, 0.005, 0.002 and 0.0005.

### Metrics (one CSV row per planning call)

| # | Metric | Definition |
|---|---|---|
| M5 | Success rate | as above, per planner × goal × IK × tier, with Wilson 95 % intervals |
| M6 | Planning time | wall time of `generatePlan` (includes request adapters). p50/p95/p99 with failures counted at the 2 s timeout, and p95 over successes only |
| M7 | Path length | joint-space Σ‖Δq‖ over the validated path and TCP arc length; each divided by the straight-line value between its first and last state |
| M8 | Duration | time-optimal parameterisation (TOTG, path tolerance 0.1, 1 ms resampling) of the validated path at scaling 1.0 with `joint_limits.yaml`; identical for every planner |
| M9 | Jerk integral | Σ‖q⃛‖² Δt with a 5-point third difference on the 1 kHz TOTG output. TOTG profiles have acceleration steps, so the value depends on the sampling rate; compare between planners only |
| M10 | Minimum clearance | minimum robot-to-scene distance (FCL, unpadded collision geometry, ACM applied) over the path sampled at 2° steps |
| M11a | Repeatability | per query, coefficient of variation of planning time and joint path length across successful repeats; median over queries |
| M11b | Determinism | `source/rv8crl_bench/test/test_determinism.py`: two runs of 10 queries × RRTConnect × 2 repeats × joint goals give identical CSVs after dropping `plan_time_s` |

### Determinism, and where it stops

`ompl::RNG::setSeed(seed)` is called before any planner exists. It does not reach MoveIt's own randomness:
the constraint samplers and the KDL plugin draw from `random_numbers::RandomNumberGenerator`, which seeds
itself from the OS. `run_bench` therefore defines that class's default constructor itself (exported from
the executable, so the dynamic linker binds MoveIt's calls to it) and derives each instance's seed from the
run seed and a counter. With that, joint-goal runs are reproducible bit for bit apart from timing.

Pose-goal runs are **not**: MoveIt samples goal states for OMPL on a background thread
(`ompl::base::GoalLazySamples` in `ompl_interface::ConstrainedGoalSampler`), so the interleaving with the
planner thread varies between runs. Pose-goal results are repeatable only statistically (M11a).

## 4. IK benchmark (`bench_ik`)

* 10,000 target poses: MoveIt `RobotState` forward kinematics of joint vectors drawn uniformly within
  limits (seed 0). Each pose also gets an independent uniformly random seed state, shared by all solvers.
* Solvers loaded through pluginlib exactly as MoveIt loads them: closed form; KDL with 5 ms (repository
  default) and 50 ms timeouts; pick_ik 1.1.2 with its defaults and with tighter thresholds (1e-5 m,
  1e-4 rad) — its default thresholds (1 mm, 1e-3 rad) are looser than the success criterion.
* Success (M1): the solver returns a solution that is within joint limits and whose `RobotState` FK is
  within 1e-4 m and 1e-3 rad of the target. Latency (M2): single-threaded `steady_clock` time of
  `searchPositionIK`, successful calls only, after 100 warm-up calls. Accuracy (M3): max error of successful
  solutions.
* Completeness (M4, 500 poses): reference = distinct in-limit solutions found by KDL and pick_ik from 200
  random seeds each. Two solutions are "the same" when no joint differs by more than 0.05 rad. A first
  version used 1e-3 rad and reported closed-form solutions as missing; the logged cases were all numerical
  solutions with 1e-6–1e-5 m error lying 1–7 mrad from a closed-form solution in poorly conditioned
  configurations, counted as dozens of "distinct" solutions per pose. `bench_ik` prints the smallest
  separation between two closed-form solutions of the same pose so the radius can be checked against it.
  Reported: the fraction of reference solutions contained in the closed-form set, and the fraction a
  one-solution-per-call solver returns.

## 5. Pick-and-place (M13)

`launch_test source/rv8crl_tasks/test/test_pick_place_launch.py runs:=50 seed:=0` on the mock-hardware demo:
object poses sampled uniformly on the table (x 0.45–0.65 m, y ±0.20 m, any yaw) from seeds 0–49. A run
succeeds only if every step succeeds, including the planning-scene checks that the object is attached after
the lift and detached after the release. Cycle time: approach start → final home, velocity/acceleration
scaling 0.5.

## 6. Harness validation (M15)

The 150 joint-goal queries are stored in a sqlite MoveIt warehouse and planned with MoveIt's own
`moveit_run_benchmark` (RRTConnect, same timeout and repeats). The comparison is planner-reported success
(ours) against MoveIt's `solved`; the pass threshold is 5 percentage points. The Humble release of
`moveit_run_benchmark` cannot run any planner (two bugs, see `patches/`); validation uses a build with those
two fixes only.

## 7. Collision-geometry cost (M12)

`scripts/profile_collision.sh`, results in `results/<date>_<sha>_collision/`. The arm's collision geometry is
switched with the xacro argument `collision:=generated|hull|visual`; the gripper geometry and the SRDF
collision matrix, which was sampled with `generated`, are the same for all three.

* **generated** — the repository's geometry: convex hull per link, CoACD parts where the hull inflates the
  volume by more than 30 %.
* **hull** — one convex hull per link (`tools/make_collision_meshes.py --single-hull`).
* **visual** — the CAD meshes, which the original repository used for collision.

For each set, two measurements run one process at a time:

* **Validity-check cost:** `collision_cost` times one full validity check (joint bounds, self collision
  with the ACM, world) for 2,000 seeded joint vectors in each of the 50 scenes, after 200 warm-up checks.
* **Planning:** RRTConnect on the first 50 joint-goal queries × 3 repeats.

The plan asked for a profile share (`perf`); `perf` is blocked on the reference laptop
(`perf_event_paranoid` = 4) and valgrind is not installed, so the check is timed directly instead.

