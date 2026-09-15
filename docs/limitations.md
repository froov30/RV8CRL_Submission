# Limitations

What this repository does **not** show, and where its numbers stop being trustworthy.

## No hardware, no dynamics

* There is no physical RV-8CRL and no link to one. Everything runs on `mock_components/GenericSystem`, which
  copies commands to states: executed trajectories are exactly the planned ones, so tracking error,
  controller tuning, friction, backlash and latency are not measured at all.
* The Gazebo path from the original repository could not start a controller manager and was removed.
* Grasping is kinematic: the object is attached to the TCP before the fingers close. Contact, slip and
  finger force are not simulated.
* There is no perception; object poses are given.

## Robot model

* **Mesh provenance and licence are not documented** in the material this repository started from. The
  arm STLs came with the Mitsubishi-derived description; confirm their licence before publishing them.
* Inertia assumes uniform density. Real links are hollow castings with motors inside, so COM and inertia
  are approximations; only the total mass (41 kg) comes from the datasheet. Elbow and forearm meshes are
  not watertight, so their mass properties use convex hulls.
* Joint acceleration limits in `joint_limits.yaml` come from the upstream generated configuration, not from
  Mitsubishi, who do not publish them. They set every trajectory duration (M8, M13). `effort` in the URDF is
  a placeholder that nothing here uses.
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
