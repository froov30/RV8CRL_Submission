#!/usr/bin/env python3
"""The MoveGroup client shared by the tasks in this package.

pick_place.py (mock hardware) and conveyor_cell.py (Gazebo) drive the same arm through the same
interface; only what they do with it differs. Everything that talks to move_group and to the planning
scene lives here so the two cannot drift apart - in particular so a grasp offset or a planner choice
fixed in one is fixed in both.
"""
import math
import time

import rclpy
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


class ArmTask(Node):
    """A node that plans and executes arm motions and edits the planning scene.

    `cfg` is the task parameter block; only the keys read here are required:
    frames.base, frames.tcp, groups.arm, planning_time, planning_attempts, velocity_scaling,
    acceleration_scaling, step_timeout.
    """

    def __init__(self, node_name, cfg):
        super().__init__(node_name)
        self.cfg = cfg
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
    def add_objects(self, objects):
        scene = PlanningScene()
        scene.world.collision_objects.extend(objects)
        return self._apply(scene)

    def remove_object(self, object_id):
        remove = CollisionObject(id=object_id, operation=CollisionObject.REMOVE)
        remove.header.frame_id = self.base
        scene = PlanningScene()
        scene.world.collision_objects.append(remove)
        return self._apply(scene)

    def attach(self, object_id, touch_links):
        msg = PlanningScene()
        aco = AttachedCollisionObject(link_name=self.tcp, touch_links=list(touch_links))
        aco.object.id = object_id
        aco.object.operation = CollisionObject.ADD
        msg.robot_state.attached_collision_objects.append(aco)
        return self._apply(msg)

    def detach(self, object_id):
        msg = PlanningScene()
        aco = AttachedCollisionObject(link_name=self.tcp)
        aco.object.id = object_id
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

    def is_attached(self, object_id):
        present = self.scene_objects()
        return None if present is None else object_id in present[1]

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
