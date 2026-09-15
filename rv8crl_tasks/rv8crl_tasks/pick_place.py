#!/usr/bin/env python3
"""Seeded pick-and-place for the RV-8CRL + Robotiq 2F-85 via the MoveGroup action.

Free-space moves (home, approach, transfer) are planned with OMPL; the vertical
descend / lift / retreat moves are Pilz LIN motions along the tool axis.
Planning-scene edits go through the synchronous /apply_planning_scene service.

Usage:
  ros2 run rv8crl_tasks pick_place --runs 20 --seed 0 --out task.csv

Exit status is 0 only if every run completed every step.
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningScene,
    PlanningSceneComponents,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from shape_msgs.msg import SolidPrimitive

OMPL = ("ompl", "RRTConnectkConfigDefault")
LIN = ("pilz_industrial_motion_planner", "LIN")


def quat_multiply(a, b):
    """Hamilton product of (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def tool_down(yaw):
    """Orientation with the TCP z-axis pointing along world -z, rotated by yaw about z."""
    rz = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    rx_pi = (1.0, 0.0, 0.0, 0.0)
    return Quaternion(**dict(zip("xyzw", quat_multiply(rz, rx_pi))))


def wrap_grasp_yaw(yaw):
    """A square object is symmetric under 90 deg: pick the yaw closest to zero."""
    return (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


def box_object(object_id, size, xyz, yaw, frame):
    obj = CollisionObject()
    obj.id = object_id
    obj.header.frame_id = frame
    obj.operation = CollisionObject.ADD
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    obj.primitive_poses = [Pose(
        position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
        orientation=Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
    )]
    return obj


class PickPlace(Node):
    def __init__(self, cfg, scene):
        super().__init__("pick_place")
        self.cfg = cfg
        self.scene = scene
        self.base = cfg["frames"]["base"]
        self.tcp = cfg["frames"]["tcp"]
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.apply_scene = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.get_scene = self.create_client(GetPlanningScene, "get_planning_scene")

    # ── infrastructure ────────────────────────────────────────────────────
    def wait_ready(self, timeout=120.0):
        deadline = time.monotonic() + timeout
        for what, ready in (
            ("move_action", lambda t: self.move.wait_for_server(timeout_sec=t)),
            ("apply_planning_scene", lambda t: self.apply_scene.wait_for_service(timeout_sec=t)),
            ("get_planning_scene", lambda t: self.get_scene.wait_for_service(timeout_sec=t)),
        ):
            if not ready(max(0.1, deadline - time.monotonic())):
                self.get_logger().error(f"{what} not available after {timeout:.0f} s")
                return False
        return True

    def _call(self, client, request, timeout):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()

    def _apply(self, scene_msg):
        scene_msg.is_diff = True
        scene_msg.robot_state.is_diff = True
        response = self._call(self.apply_scene, ApplyPlanningScene.Request(scene=scene_msg), 10.0)
        return bool(response and response.success)

    # ── planning scene ────────────────────────────────────────────────────
    def reset_scene(self, object_pose):
        """Remove any previous object (world or attached), then add table(s) and the object."""
        obj = self.cfg["object"]
        present = self.scene_objects()
        if present is None:
            return False
        world_ids, attached_ids = present
        if obj["id"] in attached_ids and not self.detach():
            return False
        if obj["id"] in attached_ids or obj["id"] in world_ids:
            # Detaching re-adds the object to the world, so always remove it afterwards.
            remove = CollisionObject(id=obj["id"], operation=CollisionObject.REMOVE)
            remove.header.frame_id = self.base
            clear = PlanningScene()
            clear.world.collision_objects.append(remove)
            if not self._apply(clear):
                return False

        add = PlanningScene()
        for item in self.scene["objects"]:
            add.world.collision_objects.append(
                box_object(item["id"], item["size"], item["position"], item["yaw"], self.base))
        x, y, yaw = object_pose
        add.world.collision_objects.append(
            box_object(obj["id"], obj["size"], (x, y, obj["size"][2] / 2 + obj["clearance"]), yaw, self.base))
        return self._apply(add)

    def attach(self):
        obj = self.cfg["object"]
        msg = PlanningScene()
        aco = AttachedCollisionObject(link_name=self.tcp, touch_links=self.cfg["gripper"]["touch_links"])
        aco.object.id = obj["id"]
        aco.object.operation = CollisionObject.ADD
        msg.robot_state.attached_collision_objects.append(aco)
        return self._apply(msg)

    def detach(self):
        msg = PlanningScene()
        aco = AttachedCollisionObject(link_name=self.tcp)
        aco.object.id = self.cfg["object"]["id"]
        aco.object.operation = CollisionObject.REMOVE
        msg.robot_state.attached_collision_objects.append(aco)
        return self._apply(msg)

    def scene_objects(self):
        """(world object ids, attached object ids), or None if the query failed."""
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                      | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        response = self._call(self.get_scene, req, 10.0)
        if response is None:
            return None
        return ({o.id for o in response.scene.world.collision_objects},
                {a.object.id for a in response.scene.robot_state.attached_collision_objects})

    def is_attached(self):
        present = self.scene_objects()
        return None if present is None else self.cfg["object"]["id"] in present[1]

    # ── motion ────────────────────────────────────────────────────────────
    def _request(self, group, planner):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.pipeline_id, req.planner_id = planner
        req.num_planning_attempts = self.cfg["planning_attempts"]
        req.allowed_planning_time = self.cfg["planning_time"]
        req.max_velocity_scaling_factor = self.cfg["velocity_scaling"]
        req.max_acceleration_scaling_factor = self.cfg["acceleration_scaling"]
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        return goal

    def joint_goal(self, group, names, values):
        goal = self._request(group, OMPL)
        goal.request.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0)
            for n, v in zip(names, values)
        ]))
        return goal

    def pose_goal(self, xyz, yaw, planner):
        goal = self._request(self.cfg["groups"]["arm"], planner)
        region = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])
        position = PositionConstraint(link_name=self.tcp, weight=1.0)
        position.header.frame_id = self.base
        position.constraint_region.primitives.append(region)
        position.constraint_region.primitive_poses.append(
            Pose(position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))))
        orientation = OrientationConstraint(
            link_name=self.tcp, orientation=tool_down(yaw), weight=1.0,
            absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01,
            absolute_z_axis_tolerance=0.01)
        orientation.header.frame_id = self.base
        goal.request.goal_constraints.append(
            Constraints(position_constraints=[position], orientation_constraints=[orientation]))
        return goal

    def execute(self, goal):
        """Send a MoveGroup goal; return the MoveItErrorCodes value (1 = SUCCESS)."""
        timeout = self.cfg["step_timeout"]
        send = self.move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=timeout)
        handle = send.result()
        if handle is None or not handle.accepted:
            return MoveItErrorCodes.FAILURE
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.0)
            return MoveItErrorCodes.TIMED_OUT
        return result.result().result.error_code.val

    # ── task ──────────────────────────────────────────────────────────────
    def run_once(self, run, seed, rng, record):
        cfg, obj = self.cfg, self.cfg["object"]
        region = cfg["pick_region"]
        x, y, yaw = (rng.uniform(*region["x"]), rng.uniform(*region["y"]), rng.uniform(*region["yaw"]))
        grasp_z = obj["grasp_height"]
        above = grasp_z + cfg["approach_height"]
        pick_yaw = wrap_grasp_yaw(yaw)
        place = cfg["place"]
        arm, gripper = cfg["groups"]["arm"], cfg["groups"]["gripper"]
        grip = [cfg["gripper_joint"]]

        def check(ok):
            return MoveItErrorCodes.SUCCESS if ok else MoveItErrorCodes.FAILURE

        steps = [
            ("scene", lambda: check(self.reset_scene((x, y, yaw)))),
            ("home", lambda: self.execute(self.joint_goal(arm, cfg["arm_joints"], cfg["home"]))),
            ("gripper_open", lambda: self.execute(self.joint_goal(gripper, grip, [cfg["gripper"]["open"]]))),
            ("approach", lambda: self.execute(self.pose_goal((x, y, above), pick_yaw, OMPL))),
            ("descend", lambda: self.execute(self.pose_goal((x, y, grasp_z), pick_yaw, LIN))),
            ("attach", lambda: check(self.attach())),
            ("gripper_close", lambda: self.execute(self.joint_goal(gripper, grip, [cfg["gripper"]["close"]]))),
            ("lift", lambda: self.execute(self.pose_goal((x, y, above), pick_yaw, LIN))),
            ("verify_attached", lambda: check(self.is_attached() is True)),
            ("transfer", lambda: self.execute(self.pose_goal((place["x"], place["y"], above), place["yaw"], OMPL))),
            ("place", lambda: self.execute(self.pose_goal((place["x"], place["y"], grasp_z), place["yaw"], LIN))),
            ("gripper_release", lambda: self.execute(self.joint_goal(gripper, grip, [cfg["gripper"]["open"]]))),
            ("detach", lambda: check(self.detach())),
            ("verify_detached", lambda: check(self.is_attached() is False)),
            ("retreat", lambda: self.execute(self.pose_goal((place["x"], place["y"], above), place["yaw"], LIN))),
            ("home_final", lambda: self.execute(self.joint_goal(arm, cfg["arm_joints"], cfg["home"]))),
        ]
        log = self.get_logger()
        log.info(f"run {run} (seed {seed}): object x={x:.3f} y={y:.3f} yaw={yaw:.3f}")
        cycle_start = None
        for name, step in steps:
            if name == "approach":
                cycle_start = time.monotonic()
            start = time.monotonic()
            code = step()
            record(run, seed, name, code == MoveItErrorCodes.SUCCESS, code, time.monotonic() - start)
            if code != MoveItErrorCodes.SUCCESS:
                log.error(f"run {run}: step '{name}' failed (error_code={code})")
                return False, None
        cycle = time.monotonic() - cycle_start
        log.info(f"run {run}: success, cycle {cycle:.2f} s")
        return True, cycle


def load_yaml(path):
    return yaml.safe_load(Path(path).read_text())


def main(argv=None):
    share = Path(get_package_share_directory("rv8crl_tasks"))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0, help="object pose seed of the first run; run i uses seed+i")
    parser.add_argument("--out", type=Path, help="per-step CSV")
    parser.add_argument("--config", type=Path, default=share / "config" / "pick_place.yaml")
    parser.add_argument("--scene", type=Path, default=share / "config" / "scene_table.yaml")
    args = parser.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])

    rclpy.init()
    node = PickPlace(load_yaml(args.config), load_yaml(args.scene))
    rows = []

    def record(run, seed, step, success, code, seconds):
        rows.append({"run": run, "seed": seed, "step": step, "success": int(success),
                     "error_code": code, "seconds": round(seconds, 4)})

    successes, cycles = 0, []
    try:
        if not node.wait_ready():
            return 1
        for run in range(args.runs):
            seed = args.seed + run
            ok, cycle = node.run_once(run, seed, np.random.default_rng(seed), record)
            successes += ok
            record(run, seed, "TOTAL", ok, MoveItErrorCodes.SUCCESS if ok else MoveItErrorCodes.FAILURE,
                   cycle if ok else float("nan"))
            if ok:
                cycles.append(cycle)
    finally:
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=["run", "seed", "step", "success", "error_code", "seconds"])
                writer.writeheader()
                writer.writerows(rows)
        summary = f"pick_place: {successes}/{args.runs} succeeded"
        if cycles:
            summary += f"; cycle time mean {np.mean(cycles):.2f} s, p95 {np.percentile(cycles, 95):.2f} s"
        node.get_logger().info(summary)
        print(summary, flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if successes == args.runs else 1


if __name__ == "__main__":
    sys.exit(main())
