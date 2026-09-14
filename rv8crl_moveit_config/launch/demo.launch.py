"""MoveIt demo on mock hardware: RSP, ros2_control, controllers, move_group, RViz.

Self-contained: it does not include MoveIt Setup Assistant sub-launches, which
rebuild their own configuration and silently load a different robot model.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from rv8crl_moveit_config import moveit_config


def _nodes(context):
    config = moveit_config(ik=LaunchConfiguration("ik").perform(context))
    controllers = PathJoinSubstitution(
        [FindPackageShare("rv8crl_description"), "config", "controllers.yaml"]
    )
    spawners = [
        Node(package="controller_manager", executable="spawner", arguments=[name])
        for name in ("joint_state_broadcaster", "rv8crl_controller", "robotiq_gripper_controller")
    ]
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[config.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[config.robot_description, controllers], output="screen"),
        *spawners,
        Node(package="rv8crl_description", executable="mimic_joint_publisher.py"),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[config.to_dict()]),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution(
                 [FindPackageShare("rv8crl_moveit_config"), "rviz", "moveit.rviz"])],
             parameters=[config.robot_description, config.robot_description_semantic,
                         config.robot_description_kinematics, config.planning_pipelines,
                         config.joint_limits],
             condition=IfCondition(LaunchConfiguration("use_rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("ik", default_value="kdl",
                              description="kinematics profile: kdl | analytic"),
        OpaqueFunction(function=_nodes),
    ])
