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
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.utilities import remove_ros_args

from rv8crl_tasks.motion import LIN, OMPL, ArmTask, box_object, wrap_grasp_yaw


class PickPlace(ArmTask):
    def __init__(self, cfg, scene):
        super().__init__("pick_place", cfg)
        self.scene = scene

    # ── planning scene ────────────────────────────────────────────────────
    def reset_scene(self, object_pose):
        """Remove any previous object (world or attached), then add table(s) and the object."""
        obj = self.cfg["object"]
        present = self.scene_objects()
        if present is None:
            return False
        world_ids, attached_ids = present
        if obj["id"] in attached_ids and not self.detach(obj["id"]):
            return False
        if obj["id"] in attached_ids or obj["id"] in world_ids:
            # Detaching re-adds the object to the world, so always remove it afterwards.
            if not self.remove_object(obj["id"]):
                return False

        objects = [box_object(item["id"], item["size"], item["position"], item["yaw"], self.base)
                   for item in self.scene["objects"]]
        x, y, yaw = object_pose
        objects.append(
            box_object(obj["id"], obj["size"], (x, y, obj["size"][2] / 2 + obj["clearance"]), yaw, self.base))
        return self.add_objects(objects)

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
            ("attach", lambda: check(self.attach(obj["id"], cfg["gripper"]["touch_links"]))),
            ("gripper_close", lambda: self.execute(self.joint_goal(gripper, grip, [cfg["gripper"]["close"]]))),
            ("lift", lambda: self.execute(self.pose_goal((x, y, above), pick_yaw, LIN))),
            ("verify_attached", lambda: check(self.is_attached(obj["id"]) is True)),
            ("transfer", lambda: self.execute(self.pose_goal((place["x"], place["y"], above), place["yaw"], OMPL))),
            ("place", lambda: self.execute(self.pose_goal((place["x"], place["y"], grasp_z), place["yaw"], LIN))),
            ("gripper_release", lambda: self.execute(self.joint_goal(gripper, grip, [cfg["gripper"]["open"]]))),
            ("detach", lambda: check(self.detach(obj["id"]))),
            ("verify_detached", lambda: check(self.is_attached(obj["id"]) is False)),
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
