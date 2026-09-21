# Limitations

What this repository does **not** show, and where its numbers stop being trustworthy.

## No hardware

There is no physical RV-8CRL and no link to one. Two simulation paths exist, selected by `sim:=` on the
description, and they are honest about different things. Every committed benchmark number was measured on
`mock`; the factory cell runs on `gz`.

### `sim:=mock` — `mock_components/GenericSystem` (the benchmark)

* Commands are copied to states, so executed trajectories are exactly the planned ones: tracking error,
  controller tuning, friction, backlash and latency are not measured at all. This is deliberate — it makes
  the planning numbers a property of the planner and not of a controller gain.
* `effort` in the URDF is ignored entirely.
* Grasping is kinematic: the object is attached to the TCP before the fingers close. Contact, slip and
  finger force are not simulated.

### `sim:=gz` — Ignition Gazebo Fortress (the factory cell)

* Physics is real: gravity, contact and controller tracking all apply, and the arm sags if it cannot
  produce the torque. The original repository's Gazebo path never started a controller manager, which is
  why it appeared to do nothing; the missing piece was the `ign_ros2_control` plugin block in the URDF.
* Joint `effort` limits are **derived, not datasheet**. Mitsubishi does not publish RV-8CRL joint torques,
  so `tools/joint_torques.py` computes them by recursive Newton–Euler over the URDF's own inertials at the
  scaling the tasks actually command, with a factor-of-2 margin. The acceleration limits they are derived
  from are themselves upstream placeholders (see below), so these are a ceiling that stops the arm
  saturating — not a claim about the real robot's motors.
* Grasping is an attachment, not friction: `rv8crl_gazebo`'s grasp plugin welds the part to the gripper
  with a `DetachableJoint`, gated on the part really being between the pads and the knuckle really being
  closed. Finger force, slip and re-grasp are still not simulated.
* The conveyor is a bespoke force model, not a Gazebo primitive. Gazebo's `TrackController` — what its own
  `conveyor.sdf` demo uses — does not drive a world-fixed belt: it subscribes, receives the commands and
  registers the contact surface, but imparts no motion, because it exists to move the *vehicle* a track
  belongs to. `source/rv8crl_gazebo/src/conveyor_system.cpp` applies tangential friction towards the belt's
  surface velocity instead, capped at μ·m·g.
* The cell picks from a standstill. The belt stops at the photo eye and the robot picks a stationary part;
  tracking a moving part is not attempted.
* One tote slot is not reachable by a straight line. The place motion is a Pilz LIN, and for one of the
  six slots the Cartesian descent passes close enough to a wrist singularity that the joint-4 velocity
  the path implies (about 14 rad/s) exceeds its limit (5.88 rad/s), so the planner rejects the path and
  the part is recorded as a `place` failure. On seed 0 this is the same slot on every run, which is why a
  six-part run places five. It is a property of the tote geometry and the LIN constraint, not a flaky
  failure: a joint-space place, or a tote moved out of that wrist configuration, would remove it.
* There is still no perception: part poses come from Gazebo's ground-truth pose feed.
* No Gazebo result is produced in CI — there is no GPU or display there — so the cell is built and
  statically tested in CI but only ever *run* locally.

## Robot model

* **Mesh provenance and licence are not documented** in the material this repository started from. The
  arm STLs came with the Mitsubishi-derived description; confirm their licence before publishing them.
* Inertia assumes uniform density. Real links are hollow castings with motors inside, so COM and inertia
  are approximations; only the total mass (41 kg) comes from the datasheet. Elbow and forearm meshes are
  not watertight, so their mass properties use convex hulls.
* Joint acceleration limits in `joint_limits.yaml` come from the upstream generated configuration, not from
  Mitsubishi, who do not publish them. They set every trajectory duration (M8, M13), and they are also the
  input `tools/joint_torques.py` derives the Gazebo `effort` limits from, so a placeholder propagates into
  both. Under `sim:=mock` `effort` is ignored; under `sim:=gz` it is the derived value.
* The TCP is measured from mesh bounding boxes, not calibrated.
* Collision geometry is conservative: hulls and decompositions inflate link volume by up to 27 % (per-link
  values in `results/model/collision_meshes.csv`).
* "Never" in the self-collision matrix means "not seen in 20,000 random samples", not proven.
* The hull/CoACD collision geometry was introduced to make collision checks cheaper than the CAD meshes. M12
  shows it does not: a validity check with its 23 convex parts is about 2× slower than with the CAD meshes or
  one hull per link. The committed benchmark keeps it so the results stay comparable; one hull per link is
  the better default for new runs.
* Unexplained: with the original hand-written matrix, move_group reported a contact between
  `gripper_robotiq_85_left_finger_link` and `left_inner_knuckle_link` when closing the gripper on the
  object, while python-fcl on the same meshes measures ≥ 5.2 mm separation over the whole stroke. The
  sampled matrix disables that pair, which removed the failure without explaining it.

## Benchmark

* One robot, one start state (`home`), one family of synthetic scenes (a shelf plus random primitives).
  Results do not transfer to other cells without re-running.
* Tiers are defined by the measurements in `docs/methodology.md`; a different definition would move queries
  between tiers.
* Planner parameters are the MoveIt defaults from the repository, not tuned per planner. Two of those
  defaults (`longest_valid_segment_fraction` 0.01 and the adapter's `resample_dt` 0.1 s) let planners return
  trajectories that collide; only RRTConnect and BiTRRT are also run with both tightened (`+fine`). BiTRRT
  cannot plan at all with the tightened check (its tree-connection range scales with the check resolution,
  see methodology), so "+fine vs defaults" is measured for RRTConnect only. PRM\*, RRT\* and CHOMP were not
  run with tightened checks, so the README decision compares RRTConnect+fine with their default configuration.
* Pilz PTP does not check collisions itself; with the pipeline's solution check disabled (as for every
  planner here) its success rate is the fraction of straight joint-space motions that happen to be free.
* The timeout (2 s), a single planning attempt and velocity scaling 1.0 are choices; other values change the
  ranking of anytime planners.
* Timing comes from a shared laptop (see `env.json`) with 4 benchmark processes in parallel. Absolute times
  are not comparable to other machines; ratios between planners measured in the same run are.
* Pose-goal runs are not bit-reproducible (MoveIt samples goals on a background thread); only joint-goal runs
  are.
* M9 (jerk) is computed on TOTG output, whose acceleration is discontinuous; the value depends on the 1 kHz
  sampling and is only meaningful as a comparison between planners.
* M10 (clearance) is sampled at 2° joint steps; validity is checked at 0.5°.
* BIT\* (not registered in MoveIt 2.5) and STOMP (not packaged for Humble) are missing.
* M15 needed two fixes to MoveIt's Humble `moveit_run_benchmark` (`patches/`). MoveIt's `final_path_correct`
  rejects many paths that the dense validator accepts, for reasons not found; the harness comparison uses
  planner-reported success only.

## Engineering

* ROS 2 Humble reaches end of life in May 2027.
* `pick_ik`, `warehouse_ros_sqlite` and the patched `moveit_ros_benchmarks` are built from source (pinned in
  `rv8crl.repos` / `scripts/prepare_moveit_benchmarks.sh`).
* The Docker image has not been built on the reference laptop (disk space), and the GitHub Actions workflow
  has not run yet (the repository has no remote). The same commands were run natively.
* `move_group` in Humble segfaults on SIGINT during shutdown; it does not affect results.
