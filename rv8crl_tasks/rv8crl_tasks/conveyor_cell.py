#!/usr/bin/env python3
"""Run the factory cell: parts arrive on the conveyor, the robot picks each one and fills the tote.

  ros2 launch rv8crl_gazebo factory.launch.py run_task:=true parts:=10
  ros2 run rv8crl_tasks conveyor_cell --parts 30 --seed 0 --out cell.csv

One part at a time. The belt runs until the part breaks the photo-eye line, stops, and the robot picks
from a standstill; picking off a moving belt is out of scope and is recorded in docs/limitations.md.

Nothing here assumes the pick worked. The part's pose comes from Gazebo's ground-truth pose feed rather
than from where it was spawned, the grasp is confirmed on the plugin's state topic before the arm lifts,
and the placement error is measured from where the part actually came to rest. A part that is never
picked reaches the end guard and is recorded as a miss rather than stalling the run.

The planning scene is built from rv8crl_gazebo's config/factory_cell.yaml - the same description the
world is generated from - so the obstacles MoveIt avoids are the obstacles that exist.

Exit status is 0 only if every part was placed, unless --allow-failures is given.
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from moveit_msgs.msg import MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.utilities import remove_ros_args
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from ros_gz_interfaces.msg import Entity
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage

from rv8crl_tasks.motion import LIN, OMPL, ArmTask, box_object, wrap_grasp_yaw

SUCCESS = MoveItErrorCodes.SUCCESS
FAILURE = MoveItErrorCodes.FAILURE


def part_sdf(name, size, mass, friction, colour):
    """A free-standing box. Inertia is the solid-box tensor for the given mass."""
    sx, sy, sz = size
    ixx = mass * (sy * sy + sz * sz) / 12.0
    iyy = mass * (sx * sx + sz * sz) / 12.0
    izz = mass * (sx * sx + sy * sy) / 12.0
    r, g, b, a = colour
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{name}">
    <link name="{name}_link">
      <inertial>
        <mass>{mass}</mass>
        <inertia><ixx>{ixx}</ixx><ixy>0</ixy><ixz>0</ixz>
                 <iyy>{iyy}</iyy><iyz>0</iyz><izz>{izz}</izz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{r * 0.5} {g * 0.5} {b * 0.5} {a}</ambient>
                  <diffuse>{r} {g} {b} {a}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class ConveyorCell(ArmTask):
    def __init__(self, cfg, cell):
        super().__init__("conveyor_cell", cfg)
        self.cell = cell
        self.poses = {}          # model name -> (x, y, z) ground truth, from Gazebo
        self.pose_stamp = {}     # model name -> monotonic time the pose was last seen
        self.grasp_state = None
        self.landed = {}         # part name -> where it actually came to rest

        self.belt = self.create_publisher(Float64, "/belt/speed", 10)
        self.grasp_cmd = self.create_publisher(String, "/rv8crl/grasp/command", 10)
        self.create_subscription(String, "/rv8crl/grasp/state", self._on_grasp, 10)
        self.create_subscription(TFMessage, "/gz/poses", self._on_poses, 50)
        self.spawn = self.create_client(SpawnEntity, "/world/factory/create")
        self.remove = self.create_client(DeleteEntity, "/world/factory/remove")

    # ── Gazebo feedback ───────────────────────────────────────────────────
    def _on_grasp(self, msg):
        self.grasp_state = msg.data

    def _on_poses(self, msg):
        now = time.monotonic()
        for tf in msg.transforms:
            # dynamic_pose/info reports a free body twice: the model, whose pose is in world
            # coordinates and is the one that moves, and its link, whose pose is relative to the model
            # and so stays at the origin. Keep both under their own names - each part's link is named
            # "<part>_link" so the two can never collide - and read the model pose.
            t = tf.transform.translation
            self.poses[tf.child_frame_id] = (t.x, t.y, t.z)
            self.pose_stamp[tf.child_frame_id] = now

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_cell_ready(self, timeout=120.0):
        if not self.wait_ready(timeout):
            return False
        for what, client in (("spawn", self.spawn), ("remove", self.remove)):
            if not client.wait_for_service(timeout_sec=timeout):
                self.get_logger().error(f"/world/factory {what} service not available")
                return False
        return self.wait_for_robot_state(timeout)

    def wait_for_robot_state(self, timeout=120.0):
        """Wait until move_group actually knows where the robot is.

        move_group offers move_action as soon as it starts, before its planning scene monitor has had a
        joint state from the controllers. Goals sent in that window are rejected outright, which is why
        the cell used to fail on its very first move to home.
        """
        deadline = time.monotonic() + timeout
        want = set(self.cfg["arm_joints"])
        while time.monotonic() < deadline:
            req = GetPlanningScene.Request()
            req.components.components = PlanningSceneComponents.ROBOT_STATE
            response = self._call(self.get_scene, req, 10.0)
            if response is not None:
                have = set(response.scene.robot_state.joint_state.name)
                if want <= have:
                    return True
            self.spin(0.5)
        self.get_logger().error("move_group never reported a robot state")
        return False

    # ── cell actions ──────────────────────────────────────────────────────
    def set_belt(self, speed):
        self.belt.publish(Float64(data=float(speed)))
        self.spin(0.2)

    def spawn_part(self, name, xyz, yaw):
        part = self.cell["part"]
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf = part_sdf(name, part["size"], part["mass"], part["friction"],
                                          part["colour"])
        req.entity_factory.pose.position.x = float(xyz[0])
        req.entity_factory.pose.position.y = float(xyz[1])
        req.entity_factory.pose.position.z = float(xyz[2])
        req.entity_factory.pose.orientation.z = math.sin(yaw / 2)
        req.entity_factory.pose.orientation.w = math.cos(yaw / 2)
        response = self._call(self.spawn, req, 15.0)
        return bool(response and response.success)

    def remove_part(self, name):
        req = DeleteEntity.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        self._call(self.remove, req, 10.0)

    def wait_for_photo_eye(self, name, timeout=60.0):
        """Belt running; return True once the part's x has passed the photo-eye line."""
        trigger = self.cell["photo_eye"]["x"]
        guard = self.cell["conveyor"]["end_guard_x"]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            pose = self.poses.get(name)
            if pose is None:
                continue
            if pose[0] >= guard - 0.05:
                self.get_logger().warning(f"{name} reached the end guard unpicked")
                return False
            if pose[0] >= trigger:
                return True
        self.get_logger().warning(f"{name} never reached the photo eye")
        return False

    def wait_until_settled(self, name, speed_limit=0.001, timeout=10.0):
        """Belt stopped; wait until the part stops sliding, then return its resting pose."""
        deadline = time.monotonic() + timeout
        last, last_t = self.poses.get(name), time.monotonic()
        while time.monotonic() < deadline:
            self.spin(0.1)
            pose = self.poses.get(name)
            if pose is None or last is None:
                last, last_t = pose, time.monotonic()
                continue
            dt = max(1e-3, time.monotonic() - last_t)
            speed = math.dist(pose, last) / dt
            last, last_t = pose, time.monotonic()
            if speed < speed_limit:
                return pose
        return self.poses.get(name)

    def gz_grasp(self, part_name, timeout=5.0):
        """Ask the plugin to weld the part on, and wait for it to say whether it did."""
        self.grasp_state = None
        self.grasp_cmd.publish(String(data=part_name))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.grasp_state is not None:
                break
        state = self.grasp_state
        if state is None:
            self.get_logger().error("the grasp plugin did not answer; is rv8crl_gazebo built?")
            return False
        if not state.startswith("attached:"):
            self.get_logger().warning(f"grasp refused: {state}")
            return False
        return True

    def gz_release(self, timeout=5.0):
        self.grasp_state = None
        self.grasp_cmd.publish(String(data=""))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.grasp_state is not None:
                return self.grasp_state.startswith("released:")
        return False

    # ── planning scene ────────────────────────────────────────────────────
    def build_scene(self, boxes):
        """The cell's static obstacles, from the same description the world is generated from."""
        return self.add_objects([
            box_object(b.full_name, b.size, b.pose, 0.0, self.base) for b in boxes if b.planner])

    # ── one part ──────────────────────────────────────────────────────────
    def run_part(self, index, rng, slot_xy, record):
        """Spawn a part, convey it, pick it, place it in `slot_xy`. Returns a result dict."""
        cfg, cell = self.cfg, self.cell
        conv, part = cell["conveyor"], cell["part"]
        jitter = part["spawn_jitter"]
        name = f"part_{index}"
        log = self.get_logger()

        dy = rng.uniform(-jitter["lateral"], jitter["lateral"])
        yaw = rng.uniform(-jitter["yaw"], jitter["yaw"])
        spawn_xyz = (conv["spawn_x"], conv["y"] + dy, conv["belt_top_z"] + part["size"][2] / 2 + 0.005)

        grasp_dz = cfg["grasp_offset_z"]
        approach = cell["pick"]["approach_height"]
        lift_z = cell["tote"]["lift_z"]
        release_z = cell["tote"]["floor_z"] + cell["tote"]["release_height"]
        arm, gripper = cfg["groups"]["arm"], cfg["groups"]["gripper"]
        grip = [cfg["gripper_joint"]]
        open_cmd, close_cmd = cfg["gripper"]["open"], cell["pick"]["grip_position"]
        result = {"part": index, "success": 0, "failed_step": "", "error_code": 0,
                  "cycle_s": float("nan"), "placement_error_m": float("nan"), "in_tote": 0}

        def check(ok):
            return SUCCESS if ok else FAILURE

        # Deliver the part to the photo eye. This is cell time, not robot time, so it is timed but the
        # failures here are misses rather than planning failures.
        if not self.spawn_part(name, spawn_xyz, yaw):
            result["failed_step"] = "spawn"
            return result
        self.set_belt(conv["speed"])
        if not self.wait_for_photo_eye(name):
            self.set_belt(0.0)
            self.remove_part(name)
            result["failed_step"] = "photo_eye"
            return result
        self.set_belt(0.0)
        resting = self.wait_until_settled(name)
        if resting is None:
            self.remove_part(name)
            result["failed_step"] = "settle"
            return result

        # Pick from where the part actually is, not from where it was spawned.
        px, py, pz = resting
        pick_yaw = wrap_grasp_yaw(yaw)
        grasp_z = pz + grasp_dz
        above = grasp_z + approach
        sx, sy = slot_xy
        log.info(f"{name}: resting at x={px:.3f} y={py:.3f} z={pz:.3f}, slot ({sx:.3f}, {sy:.3f})")

        steps = [
            ("scene_part", lambda: check(self.add_objects(
                [box_object(name, part["size"], (px, py, pz), yaw, self.base)]))),
            ("gripper_open", lambda: self.execute(self.joint_goal(gripper, grip, [open_cmd]))),
            ("approach", lambda: self.execute(self.pose_goal((px, py, above), pick_yaw, OMPL))),
            ("descend", lambda: self.execute(self.pose_goal((px, py, grasp_z), pick_yaw, LIN))),
            # The scene attach comes BEFORE the fingers close, as in pick_place: while the part is
            # still a world object, closing the gripper onto it is a collision and the gripper plan
            # fails outright. Attaching first makes the contact allowed via touch_links. The physical
            # weld comes after, because the plugin refuses unless the knuckle has actually closed.
            ("scene_attach", lambda: check(self.attach(name, cfg["gripper"]["touch_links"]))),
            ("gripper_close", lambda: self.execute(self.joint_goal(gripper, grip, [close_cmd]))),
            ("gz_attach", lambda: check(self.gz_grasp(name))),
            ("lift", lambda: self.execute(self.pose_goal((px, py, above), pick_yaw, LIN))),
            ("transfer", lambda: self.execute(self.pose_goal((sx, sy, lift_z), 0.0, OMPL))),
            ("place", lambda: self.execute(self.pose_goal((sx, sy, release_z), 0.0, LIN))),
            # Open the fingers while the part is still attached, as in pick_place. Detaching first
            # turns the part back into a world obstacle sitting between the pads, and the gripper plan
            # is then a collision with it.
            ("gripper_release", lambda: self.execute(self.joint_goal(gripper, grip, [open_cmd]))),
            ("gz_release", lambda: check(self.gz_release())),
            ("scene_detach", lambda: check(self.detach(name))),
            # Put the part in the planning scene where it actually came to rest, so the next part is
            # planned around the tray as it really is rather than as it was predicted to be.
            ("reseat", lambda: check(self.reseat(name, part["size"]))),
            ("retreat", lambda: self.execute(self.pose_goal((sx, sy, lift_z), 0.0, LIN))),
            ("home", lambda: self.execute(self.joint_goal(arm, cfg["arm_joints"], cfg["home"]))),
        ]

        cycle_start = self.get_clock().now()
        for step, run in steps:
            code = run()
            record(index, step, code == SUCCESS, code)
            if code != SUCCESS:
                log.error(f"{name}: step '{step}' failed (error_code={code})")
                result["failed_step"] = step
                result["error_code"] = int(code)
                self.recover(name)
                return result
        result["cycle_s"] = (self.get_clock().now() - cycle_start).nanoseconds / 1e9

        # Where did it actually land? Measured during the reseat step above, after it settled, so a
        # part that bounces out of the tray is not counted as placed.
        final = self.landed.get(name)
        if final is not None:
            result["placement_error_m"] = math.dist(final[:2], (sx, sy))
            result["in_tote"] = int(self.inside_tote(final))
        result["success"] = int(result["in_tote"] == 1)
        if not result["success"]:
            result["failed_step"] = "landed_outside_tote"
        log.info(f"{name}: cycle {result['cycle_s']:.2f} s, placement error "
                 f"{result['placement_error_m'] * 1000:.0f} mm, in tote {bool(result['in_tote'])}")
        return result

    def go_home(self, attempts=3):
        """Move to home, retrying: the first goal after bringup can still be rejected."""
        for attempt in range(attempts):
            code = self.execute(self.joint_goal(self.cfg["groups"]["arm"], self.cfg["arm_joints"],
                                                self.cfg["home"]))
            if code == SUCCESS:
                return True
            self.get_logger().warning(f"home move rejected (error_code={code}), attempt {attempt + 1}")
            self.spin(3.0)
        self.get_logger().error("could not reach the home pose")
        return False

    def reseat(self, name, size):
        """Re-add the part to the planning scene at the pose Gazebo says it settled into."""
        self.spin(1.0)
        resting = self.wait_until_settled(name)
        if resting is None:
            return False
        self.landed[name] = resting
        return self.remove_object(name) and self.add_objects(
            [box_object(name, size, resting, 0.0, self.base)])

    def inside_tote(self, xyz):
        tote = self.cell["tote"]
        cx, cy = tote["centre_xy"]
        ix, iy, iz = tote["inner"]
        return (abs(xyz[0] - cx) <= ix / 2 and abs(xyz[1] - cy) <= iy / 2
                and tote["floor_z"] - 0.02 <= xyz[2] <= tote["floor_z"] + iz + 0.05)

    def recover(self, name):
        """Leave the cell usable for the next part after a failed one."""
        self.gz_release()
        self.detach(name)
        self.remove_object(name)
        self.remove_part(name)
        self.set_belt(0.0)
        self.execute(self.joint_goal(self.cfg["groups"]["arm"], self.cfg["arm_joints"],
                                     self.cfg["home"]))


def main(argv=None):
    import yaml
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("rv8crl_tasks"))
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--parts", type=int, default=6)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", type=Path, help="per-part CSV")
    parser.add_argument("--steps-out", type=Path, help="per-step CSV")
    parser.add_argument("--config", type=Path, default=share / "config" / "conveyor_cell.yaml")
    parser.add_argument("--cell", type=Path, default=None,
                        help="cell description (default: rv8crl_gazebo's factory_cell.yaml)")
    parser.add_argument("--allow-failures", action="store_true",
                        help="exit 0 even if some parts were not placed")
    args = parser.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])

    # The cell description and the box list come from rv8crl_gazebo, so the planning scene is built
    # from the same file the world is.
    from rv8crl_gazebo import cell as cellmod

    cell = cellmod.load(args.cell) if args.cell else cellmod.load()
    slots = cellmod.slot_centres(cell)
    cfg = yaml.safe_load(args.config.read_text())

    rclpy.init()
    node = ConveyorCell(cfg, cell)
    rows, steps = [], []

    def record(part, step, ok, code):
        steps.append({"part": part, "step": step, "success": int(ok), "error_code": int(code)})

    try:
        if not node.wait_cell_ready():
            return 1
        if not node.build_scene(cellmod.boxes(cell)):
            node.get_logger().error("could not build the planning scene")
            return 1
        node.set_belt(0.0)
        if not node.go_home():
            return 1

        rng = np.random.default_rng(args.seed)
        for i in range(args.parts):
            rows.append(node.run_part(i, rng, slots[i % len(slots)], record))
        node.set_belt(0.0)
    finally:
        placed = sum(r["success"] for r in rows)
        if args.out:
            _write_csv(args.out, rows, ["part", "success", "failed_step", "error_code", "cycle_s",
                                        "placement_error_m", "in_tote"])
        if args.steps_out:
            _write_csv(args.steps_out, steps, ["part", "step", "success", "error_code"])
        print(_summary(rows, placed, args.parts), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if (placed == args.parts or args.allow_failures) else 1


def _write_csv(path, rows, fields):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _summary(rows, placed, total):
    line = f"conveyor_cell: {placed}/{total} parts placed"
    cycles = [r["cycle_s"] for r in rows if r["success"] and not math.isnan(r["cycle_s"])]
    errors = [r["placement_error_m"] for r in rows if r["success"]
              and not math.isnan(r["placement_error_m"])]
    if cycles:
        line += (f"; cycle mean {np.mean(cycles):.2f} s, p95 {np.percentile(cycles, 95):.2f} s"
                 f"; throughput {60.0 / np.mean(cycles):.1f} parts/min")
    if errors:
        line += f"; placement error p50 {np.percentile(errors, 50) * 1000:.0f} mm"
    missed = [r["failed_step"] for r in rows if not r["success"]]
    if missed:
        line += f"; failures: {', '.join(sorted(set(missed)))}"
    return line


if __name__ == "__main__":
    sys.exit(main())
