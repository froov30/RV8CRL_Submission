#!/usr/bin/env python3
"""
pick_and_place.py
-----------------
Pick-and-place demonstration for the RV-8CRL-D with Robotiq 2F-85
gripper using the MoveGroup action interface (no moveit_py needed).

Uses:
  - /move_group (MoveGroup action) for arm planning + execution
  - /execute_trajectory (ExecuteTrajectory action) for executing plans
  - /collision_object topic for planning scene management
  - /attached_collision_object topic for attach/detach

Works with both:
  - demo.launch.py  (fake_components hardware, RViz only)
  - sim_pick_and_place.launch.py  (Ignition Gazebo + MoveIt)

Usage:
  ros2 run melfa_rv8crl_moveit_config pick_and_place.py
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    PlanningOptions,
    Constraints,
    JointConstraint,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
    CollisionObject,
    AttachedCollisionObject,
    WorkspaceParameters,
    RobotState,
)
from moveit_msgs.srv import GetPlanningScene
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import (
    PoseStamped,
    Pose,
    Point,
    Quaternion,
    Vector3,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
import math
import copy


# ─────────────────────────────────────────────────────────────────────────────
# Configuration — adjust to match your actual scene
# ─────────────────────────────────────────────────────────────────────────────

PLANNING_GROUP_ARM     = "arm"
PLANNING_GROUP_GRIPPER = "gripper"
BASE_FRAME             = "world"
EEF_LINK               = "rv8crl_hand_flange"

# Arm joints (order matches SRDF chain)
ARM_JOINTS = [
    "rv8crl_joint_1",
    "rv8crl_joint_2",
    "rv8crl_joint_3",
    "rv8crl_joint_4",
    "rv8crl_joint_5",
    "rv8crl_joint_6",
]

# Gripper joint
GRIPPER_JOINT = "gripper_robotiq_85_left_knuckle_joint"

# SRDF named poses (joint values)
HOME_JOINTS  = [0.0, 0.0, 1.5708, 0.0, 0.0, 0.0]
READY_JOINTS = [0.0, -0.7854, 1.5708, 0.0, 0.7854, 0.0]

# Gripper positions (radians)
GRIPPER_OPEN  = 0.0
GRIPPER_CLOSE = 0.55   # partial grasp

# Pick location (Cartesian, in BASE_FRAME)
PICK_POSITION    = Point(x=0.50, y=0.0, z=0.10)
PICK_ORIENTATION = Quaternion(x=0.0, y=0.7071, z=0.0, w=0.7071)  # EEF down
APPROACH_HEIGHT  = 0.15  # metres above pick/place

# Place location
PLACE_POSITION    = Point(x=0.40, y=0.30, z=0.10)
PLACE_ORIENTATION = Quaternion(x=0.0, y=0.7071, z=0.0, w=0.7071)

# Object
OBJECT_ID   = "pick_object"
OBJECT_SIZE = [0.06, 0.06, 0.10]   # x, y, z

# Velocity scaling
MAX_VEL_FACTOR   = 0.3
MAX_ACCEL_FACTOR = 0.3


# ─────────────────────────────────────────────────────────────────────────────
# Main Node
# ─────────────────────────────────────────────────────────────────────────────

class PickAndPlace(Node):

    def __init__(self):
        super().__init__("pick_and_place")
        self._cb_group = ReentrantCallbackGroup()

        # MoveGroup action client
        self._move_group_client = ActionClient(
            self, MoveGroup, "move_action",
            callback_group=self._cb_group,
        )

        # Collision object publishers
        self._collision_pub = self.create_publisher(
            CollisionObject, "/collision_object", 10)
        self._attached_pub = self.create_publisher(
            AttachedCollisionObject, "/attached_collision_object", 10)

        # Joint state subscriber
        self._current_joints = {}
        self._joint_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_cb, 10,
            callback_group=self._cb_group,
        )

    def _joint_cb(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self._current_joints[name] = msg.position[i]

    # ── MoveGroup action helpers ──────────────────────────────────────────

    def _make_joint_goal(self, group: str, joint_names: list,
                         joint_values: list) -> MoveGroup.Goal:
        """Create a MoveGroup goal from joint targets."""
        goal = MoveGroup.Goal()

        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = MAX_VEL_FACTOR
        req.max_acceleration_scaling_factor = MAX_ACCEL_FACTOR

        # Workspace bounds
        req.workspace_parameters.header.frame_id = BASE_FRAME
        req.workspace_parameters.min_corner = Vector3(x=-2.0, y=-2.0, z=-2.0)
        req.workspace_parameters.max_corner = Vector3(x=2.0, y=2.0, z=2.0)

        # Joint constraints
        constraints = Constraints()
        for name, val in zip(joint_names, joint_values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = val
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)

        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        return goal

    def _make_pose_goal(self, group: str, position: Point,
                        orientation: Quaternion) -> MoveGroup.Goal:
        """Create a MoveGroup goal from a Cartesian pose target."""
        goal = MoveGroup.Goal()

        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = MAX_VEL_FACTOR
        req.max_acceleration_scaling_factor = MAX_ACCEL_FACTOR

        req.workspace_parameters.header.frame_id = BASE_FRAME
        req.workspace_parameters.min_corner = Vector3(x=-2.0, y=-2.0, z=-2.0)
        req.workspace_parameters.max_corner = Vector3(x=2.0, y=2.0, z=2.0)

        constraints = Constraints()

        # Position constraint
        pc = PositionConstraint()
        pc.header.frame_id = BASE_FRAME
        pc.link_name = EEF_LINK
        pc.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)

        bv = BoundingVolume()
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [0.001]  # tolerance sphere
        bv.primitives.append(prim)

        prim_pose = Pose()
        prim_pose.position = position
        prim_pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        bv.primitive_poses.append(prim_pose)

        pc.constraint_region = bv
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        # Orientation constraint
        oc = OrientationConstraint()
        oc.header.frame_id = BASE_FRAME
        oc.link_name = EEF_LINK
        oc.orientation = orientation
        oc.absolute_x_axis_tolerance = 0.01
        oc.absolute_y_axis_tolerance = 0.01
        oc.absolute_z_axis_tolerance = 0.01
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)

        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        return goal

    def send_goal(self, goal: MoveGroup.Goal, label: str) -> bool:
        """Send a MoveGroup goal and wait for result."""
        self.get_logger().info(f"  Planning + executing: {label} …")

        if not self._move_group_client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error("MoveGroup action server not available!")
            return False

        future = self._move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"  Goal rejected: {label}")
            return False

        self.get_logger().info(f"  Goal accepted, waiting for result: {label}")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f"  No result received: {label}")
            return False

        error_code = result.result.error_code.val
        if error_code == 1:  # SUCCESS
            self.get_logger().info(f"  ✓ Success: {label}")
            return True
        else:
            self.get_logger().error(
                f"  ✗ Failed: {label} (error_code={error_code})")
            return False

    # ── Convenience methods ───────────────────────────────────────────────

    def move_arm_joints(self, joints: list, label: str) -> bool:
        goal = self._make_joint_goal(PLANNING_GROUP_ARM, ARM_JOINTS, joints)
        return self.send_goal(goal, label)

    def move_arm_pose(self, position: Point, orientation: Quaternion,
                      label: str) -> bool:
        goal = self._make_pose_goal(PLANNING_GROUP_ARM, position, orientation)
        return self.send_goal(goal, label)

    def move_gripper(self, value: float, label: str) -> bool:
        goal = self._make_joint_goal(
            PLANNING_GROUP_GRIPPER, [GRIPPER_JOINT], [value])
        return self.send_goal(goal, label)

    # ── Planning scene management ─────────────────────────────────────────

    def add_collision_object(self, position: Point):
        co = CollisionObject()
        co.id = OBJECT_ID
        co.header.frame_id = BASE_FRAME
        co.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = OBJECT_SIZE

        obj_pose = Pose()
        obj_pose.position = position
        obj_pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        co.primitives = [prim]
        co.primitive_poses = [obj_pose]
        self._collision_pub.publish(co)
        time.sleep(0.5)
        self.get_logger().info(f"  Added collision object '{OBJECT_ID}'")

    def attach_object(self):
        aco = AttachedCollisionObject()
        aco.link_name = EEF_LINK
        aco.object.id = OBJECT_ID
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = [
            "gripper_robotiq_85_left_finger_link",
            "gripper_robotiq_85_right_finger_link",
            "gripper_robotiq_85_left_finger_tip_link",
            "gripper_robotiq_85_right_finger_tip_link",
            "gripper_robotiq_85_left_inner_knuckle_link",
            "gripper_robotiq_85_right_inner_knuckle_link",
            "gripper_robotiq_85_left_knuckle_link",
            "gripper_robotiq_85_right_knuckle_link",
            "gripper_robotiq_85_base_link",
        ]
        self._attached_pub.publish(aco)
        time.sleep(0.4)
        self.get_logger().info(f"  Attached '{OBJECT_ID}' to '{EEF_LINK}'")

    def detach_object(self):
        aco = AttachedCollisionObject()
        aco.link_name = EEF_LINK
        aco.object.id = OBJECT_ID
        aco.object.operation = CollisionObject.REMOVE
        self._attached_pub.publish(aco)
        time.sleep(0.4)
        self.get_logger().info(f"  Detached '{OBJECT_ID}'")

    def remove_collision_object(self):
        co = CollisionObject()
        co.id = OBJECT_ID
        co.operation = CollisionObject.REMOVE
        self._collision_pub.publish(co)
        time.sleep(0.4)
        self.get_logger().info(f"  Removed '{OBJECT_ID}'")


# ─────────────────────────────────────────────────────────────────────────────
# Pick-and-place sequence
# ─────────────────────────────────────────────────────────────────────────────

def run(node: PickAndPlace):
    log = node.get_logger()
    log.info("=" * 60)
    log.info("RV-8CRL Pick-and-Place Sequence")
    log.info("=" * 60)

    # Step 0: Add collision object at pick location
    log.info("[0/9] Adding collision object …")
    node.add_collision_object(PICK_POSITION)

    # Step 1: Move to home
    log.info("[1/9] Moving to home …")
    if not node.move_arm_joints(HOME_JOINTS, "home"):
        return False

    # Step 2: Open gripper
    log.info("[2/9] Opening gripper …")
    if not node.move_gripper(GRIPPER_OPEN, "gripper open"):
        return False

    # Step 3: Move to approach pose above pick
    approach_pos = copy.deepcopy(PICK_POSITION)
    approach_pos.z += APPROACH_HEIGHT
    log.info("[3/9] Moving to approach above pick …")
    if not node.move_arm_pose(approach_pos, PICK_ORIENTATION, "approach pick"):
        return False

    # Step 4: Descend to grasp pose
    log.info("[4/9] Descending to grasp …")
    if not node.move_arm_pose(PICK_POSITION, PICK_ORIENTATION, "grasp pose"):
        return False

    # Step 5: Close gripper
    log.info("[5/9] Closing gripper (grasp) …")
    if not node.move_gripper(GRIPPER_CLOSE, "gripper close"):
        return False
    time.sleep(0.3)
    node.attach_object()

    # Step 6: Lift
    log.info("[6/9] Lifting …")
    if not node.move_arm_pose(approach_pos, PICK_ORIENTATION, "lift"):
        return False

    # Step 7: Move to place approach
    place_approach = copy.deepcopy(PLACE_POSITION)
    place_approach.z += APPROACH_HEIGHT
    log.info("[7/9] Moving to place approach …")
    if not node.move_arm_pose(place_approach, PLACE_ORIENTATION, "approach place"):
        return False

    # Step 8: Descend to place
    log.info("[8/9] Descending to place …")
    if not node.move_arm_pose(PLACE_POSITION, PLACE_ORIENTATION, "place pose"):
        return False

    # Step 9: Open gripper (release)
    log.info("[9/9] Opening gripper (release) …")
    if not node.move_gripper(GRIPPER_OPEN, "gripper open"):
        return False
    time.sleep(0.3)
    node.detach_object()
    node.remove_collision_object()

    # Return home
    log.info("[+] Retreating …")
    node.move_arm_pose(place_approach, PLACE_ORIENTATION, "retreat")
    log.info("[+] Returning home …")
    node.move_arm_joints(HOME_JOINTS, "home final")

    log.info("=" * 60)
    log.info("✅  Pick-and-Place COMPLETE")
    log.info("=" * 60)
    return True


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()

    node.get_logger().info("Waiting for MoveGroup action server …")
    node._move_group_client.wait_for_server(timeout_sec=60.0)
    node.get_logger().info("MoveGroup ready — starting in 3 s …")

    # Let joint_states populate
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(2.0)

    try:
        run(node)
    except Exception as exc:
        node.get_logger().error(f"Failed: {exc}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
