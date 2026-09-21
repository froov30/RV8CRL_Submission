# Runtime truth table — original sources (commit 843118b)

Recorded 2026-09-15 on the pre-rebuild workspace (`install/` built 2026-08-06 from
`RV8CRL_Submission/src`), ROS 2 Humble, Intel i5-10300H, 8 threads, 7 GB RAM.
Each launch path was started headless (`QT_QPA_PLATFORM=offscreen`, isolated
`ROS_DOMAIN_ID`), left running for the stated time, then probed with
`ros2 node list`, `ros2 control list_controllers`,
`ros2 topic echo /joint_states --once --field name` and `ros2 topic hz /joint_states`.

| # | Path (as documented) | Wait | Controllers active | `/joint_states` | Task result | Verdict |
|---|---|---|---|---|---|---|
| 1 | `ros2 launch melfa_description view_rv8crl.launch.py` | 20 s | n/a (no controller manager by design) | 6 arm joints @ 10 Hz from JSP-GUI | n/a | **Works** (RViz itself cannot render offscreen — probe limitation, not a repo defect) |
| 2 | `ros2 launch melfa_rv8crl_moveit_config demo.launch.py use_rviz:=false` + `ros2 run melfa_rv8crl_moveit_config pick_and_place.py` | 30 s | `rv8crl_controller`, `joint_state_broadcaster`, `robotiq_gripper_controller` | 7 joints @ ~572 Hz (JSB) + mimic publisher | **Fails at step [2/9] "gripper open" (error_code 99999) after 5 s; process exits 0** | **Broken** |
| 3 | README "MoveIt2 with Controllers": `rv8crl_control.launch.py use_fake_hardware:=true robot_controller:=rv8crl_controller` + `move_group.launch.py` | 35 s | `rv8crl_controller`, `joint_state_broadcaster` (no gripper controller) | 7 joints @ ~286 Hz | not run | **Broken**: move_group loads model `rv8crl` (arm only) and logs 10,262 "Joint 'gripper_…' not found in model 'rv8crl'" errors in 35 s |
| 4 | `ros2 launch melfa_rv8crl_moveit_config sim_pick_and_place.launch.py start_rviz:=false` | 45 s | **none — `/controller_manager` never appears** | **not published** | not run | **Broken** |

## Observations that refine the audit

- **L10 is worse than predicted.** `demo.launch.py` is affected too, not only the
  README three-terminal path: move_group in path 2 logs `Loading robot model 'rv8crl'`,
  `Group 'gripper' must have at least one valid joint`, `Failed to add group 'gripper'`,
  and 84,362 "not found in model" errors. The static arm-only `rv8crl.urdf` referenced by
  `.setup_assistant` is what MoveIt plans with. This is why the pick-and-place dies at
  the gripper step, before it ever reaches the (also wrong) grasp pose (L3/L4).
- **L7 confirmed.** `pick_and_place.py` logged `✗ Failed: gripper open` and exited 0.
- **L12 confirmed.** `spawner_robotiq_gripper_controller`: "Controller 'robotiq_gripper_controller'
  can not be configured from 'active' state" → spawner process dies with exit code 1.
- **L9 confirmed.** With the GUI, `ign gazebo` exits immediately offscreen and, being a
  required process, tears down the launch. Re-run with a scratch copy that only adds
  `-s` (server-only) to `gz_args`: `create` reports "OK creation of entity", the
  `spawner_joint_state_broadcaster` then loops on "Could not contact service
  /controller_manager/list_controllers" for the whole run, and `/joint_states` is never
  published — the spawned URDF has no ros2_control Gazebo plugin.
- In path 3 the ros2_control system exposes `gripper_robotiq_85_left_knuckle_joint`
  although the URDF loaded by `rv8crl_control.launch.py` contains no gripper links
  (`hardware.xacro` adds the joint whenever `use_fake_hardware` is true).

M13 baseline (original `pick_and_place.py`, seed-less, 1 run): **0/1**.

## Root cause of the demo loading the wrong model

`moveit_configs_utils.launches.generate_demo_launch` (Humble,
`/opt/ros/humble/lib/python3.10/site-packages/moveit_configs_utils/launches.py:304-318`)
does not use the `MoveItConfigs` object it is given for robot_state_publisher or
move_group: it includes the package's own `launch/rsp.launch.py` and
`launch/move_group.launch.py`. Those Setup Assistant stubs call
`MoveItConfigsBuilder(...).to_moveit_configs()` with no overrides, which reads
`.setup_assistant` and loads the static arm-only `rv8crl.urdf`. The explicit gripper
URDF in the original `demo.launch.py` only reached `ros2_control_node`.

## After WP-1 (commit introducing `source/rv8crl_moveit_config/launch/demo.launch.py`)

| Path | Controllers active | `/joint_states` | Original `pick_and_place.py` |
|---|---|---|---|
| `ros2 launch rv8crl_moveit_config demo.launch.py use_rviz:=false` | `joint_state_broadcaster`, `rv8crl_controller`, `robotiq_gripper_controller` | 7 joints (+ mimic publisher) | Steps 0–3 succeed (home, gripper open, approach); **step [4/9] grasp fails** after the 10 s planning budget: OMPL `RRTConnect: Unable to sample any valid states for goal tree` ×4 — the goal places the flange inside the collision box, as predicted by audit finding L4. Exit status still 0 (L7). |

## After WP-4 (`rv8crl_tasks`)

`launch_test source/rv8crl_tasks/test/test_pick_place_launch.py runs:=20 seed:=0` →
**20/20 succeeded; cycle time mean 3.59 s, p95 4.32 s** (approach → final home,
mock hardware, velocity/acceleration scaling 0.5). Fixes that were required, each
confirmed by a failing run first:

1. Tool orientation: TCP z along world −z (180° about x, composed with a yaw).
2. Grasp target is the TCP frame, not the flange.
3. Scene reset must not remove objects that are absent: `ApplyPlanningScene`
   returns failure for the whole diff ("Attached body 'pick_object' not found").
4. Object 2 mm above the table: an attached object at zero distance from the
   table invalidates every state, so the gripper-close goal could not be sampled.
5. Grasp depth 20 mm below the object top: at 32 mm the gripper base link
   collides with the object (measured link extents in the TCP frame).
6. Collision matrix regenerated by sampling (`tools/collision_matrix.py`, 20,000
   samples): with the hand-written matrix, move_group reported a contact between
   `left_finger_link` and `left_inner_knuckle_link` when closing on the object and
   rejected the goal. python-fcl on the same meshes measures ≥ 5.2 mm separation
   between that pair over the full gripper stroke, and `/check_state_validity` with
   the arm at home reports no contact at any gripper position — **why move_group saw
   the contact in the grasp configuration is unclear**. The pair is now disabled as
   `Never` on sampling evidence, which removes the failure but does not explain it.
