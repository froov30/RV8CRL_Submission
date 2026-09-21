#!/usr/bin/env python3
"""Give ign_ros2_control's mimic followers their real joint names.

ign_ros2_control registers each mimic follower as its own state interface called "<joint>_mimic", so
/joint_states carries six names that do not exist in the robot model. move_group logs
"Joint 'gripper_robotiq_85_right_knuckle_joint_mimic' not found in model" for every one of them on every
message - 74,805 error lines in 100 seconds of a headless run, which buries anything real.

Filtering them out at the broadcaster is not an option: joint_state_broadcaster's `joints`/`interfaces`
parameters switch it to custom-interface mode, where it stops publishing /joint_states at all and
move_group then fails every motion with CONTROL_FAILED for want of a current state.

So the names are corrected here instead, and move_group reads the corrected topic. Nothing is dropped:
the follower positions are the simulator's own, and they arrive under the names the URDF uses.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState

SUFFIX = "_mimic"


class JointStateFilter(Node):
    def __init__(self):
        super().__init__("joint_state_filter")
        self.declare_parameter("input_topic", "/joint_states")
        self.declare_parameter("output_topic", "/joint_states_filtered")
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(
            JointState, self.get_parameter("output_topic").value, qos)
        self.create_subscription(
            JointState, self.get_parameter("input_topic").value, self.forward, qos)

    def forward(self, msg):
        out = JointState()
        out.header = msg.header
        out.name = [n[:-len(SUFFIX)] if n.endswith(SUFFIX) else n for n in msg.name]
        out.position = msg.position
        out.velocity = msg.velocity
        out.effort = msg.effort
        self.pub.publish(out)


def main(argv=None):
    rclpy.init(args=argv)
    node = JointStateFilter()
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
