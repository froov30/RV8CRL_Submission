#!/usr/bin/env python3
"""
mimic_joint_publisher.py
------------------------
Subscribes to /joint_states (from joint_state_broadcaster or
joint_state_publisher_gui), computes Robotiq 2F-85 mimic joint
values, and re-publishes a merged JointState message back to
/joint_states.

A loop-guard prevents re-processing a message that already
contains the mimic joints, so there is no publish loop.

Required because fake_components/GenericSystem in ROS 2 Humble
does NOT compute mimic joint values from URDF <mimic> tags.

Mimic multipliers from robotiq_2f_85_macro.urdf.xacro:
  right_knuckle_joint       = left_knuckle * -1
  left_inner_knuckle_joint  = left_knuckle *  1
  right_inner_knuckle_joint = left_knuckle * -1
  left_finger_tip_joint     = left_knuckle * -1
  right_finger_tip_joint    = left_knuckle * -1
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

LEADER = "gripper_robotiq_85_left_knuckle_joint"

MIMIC = {
    "gripper_robotiq_85_right_knuckle_joint":       -1.0,
    "gripper_robotiq_85_left_inner_knuckle_joint":   1.0,
    "gripper_robotiq_85_right_inner_knuckle_joint": -1.0,
    "gripper_robotiq_85_left_finger_tip_joint":     -1.0,
    "gripper_robotiq_85_right_finger_tip_joint":    -1.0,
}


class MimicJointPublisher(Node):

    def __init__(self):
        super().__init__("mimic_joint_publisher")

        self._sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._callback,
            10,
        )

        self._pub = self.create_publisher(
            JointState,
            "/joint_states",
            10,
        )

        self.get_logger().info(
            "Mimic joint publisher ready — augmenting /joint_states with gripper mimic joints"
        )

    def _callback(self, msg: JointState):
        # Loop-guard: skip if mimic joints are already present in this message
        if any(name in msg.name for name in MIMIC):
            return

        if LEADER not in msg.name:
            return

        idx = msg.name.index(LEADER)
        has_pos = bool(msg.position) and len(msg.position) > idx
        has_vel = bool(msg.velocity) and len(msg.velocity) > idx

        leader_pos = msg.position[idx] if has_pos else 0.0
        leader_vel = msg.velocity[idx] if has_vel else 0.0

        out = JointState()
        out.header   = msg.header
        out.name     = list(msg.name)
        out.position = list(msg.position) if msg.position else [0.0] * len(msg.name)
        out.velocity = list(msg.velocity) if msg.velocity else [0.0] * len(msg.name)
        out.effort   = list(msg.effort)   if msg.effort   else [0.0] * len(msg.name)

        for name, mult in MIMIC.items():
            out.name.append(name)
            out.position.append(leader_pos * mult)
            out.velocity.append(leader_vel * mult)
            out.effort.append(0.0)

        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MimicJointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()