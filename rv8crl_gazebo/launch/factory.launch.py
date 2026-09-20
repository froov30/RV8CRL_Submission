"""Bring up the RV-8CRL factory cell in Ignition Gazebo, with MoveIt.

  ros2 launch rv8crl_gazebo factory.launch.py                                   # watch it
  ros2 launch rv8crl_gazebo factory.launch.py rviz:=true run_task:=true parts:=10
  ros2 launch rv8crl_gazebo factory.launch.py headless:=true run_task:=true parts:=30

Startup is ordered by process exit, not by timers: the robot is spawned only once Gazebo is up, the
controllers only once the robot exists, and move_group only once the controllers are running.

Under sim:=gz there is no ros2_control_node. The controller manager lives inside Gazebo, hosted by the
IgnitionROS2ControlPlugin in the robot description and stepped by the simulation clock; that plugin
being absent is why the original repository's Gazebo world never moved.
"""
import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rv8crl_moveit_config import moveit_config

PKG = get_package_share_directory("rv8crl_gazebo")
DESC = get_package_share_directory("rv8crl_description")
ARROW = {"GZ_TO_ROS": "[", "ROS_TO_GZ": "]", "BIDIRECTIONAL": "@"}
FILTERED = "/joint_states_filtered"  # see rv8crl_gazebo/joint_state_filter.py

ARGS = [
    ("headless", "false", "run Gazebo without its GUI (server only)"),
    ("rviz", "false", "also start RViz"),
    ("run_task", "false", "run the conveyor cell task node once everything is up"),
    ("parts", "10", "number of parts for the task node"),
    ("seed", "0", "seed for part placement"),
    ("ik", "analytic", "kinematics plugin: analytic or kdl"),
    ("out", "", "CSV the task node writes its per-part results to"),
    ("world", os.path.join(PKG, "worlds", "factory_cell.sdf"), "world to load"),
]


def bridge_node(use_sim_time=True):
    """One parameter_bridge for everything in config/bridge.yaml.

    parameter_bridge names a topic once and uses that name on both sides, so where the ROS and Gazebo
    names differ the bridge is created under the Gazebo name and remapped to the ROS one.
    """
    cfg = yaml.safe_load(open(os.path.join(PKG, "config", "bridge.yaml")))
    arguments, remappings = [], []
    for t in cfg.get("topics", []):
        arguments.append(f"{t['gz']}@{t['ros_type']}{ARROW[t['direction']]}{t['gz_type']}")
        if t["gz"] != t["ros"]:
            remappings.append((t["gz"], t["ros"]))
    for s in cfg.get("services", []):
        arguments.append(f"{s['ros']}@{s['ros_type']}")
    return Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                arguments=arguments, remappings=remappings,
                parameters=[{"use_sim_time": use_sim_time}])


def gazebo_environment():
    """sdformat resolves package:// as model://<pkg>/..., so share directories must be on the resource
    path; the ros2_control system plugin is found on the system plugin path."""
    prefixes = [p for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if p]
    def joined(var, sub):
        existing = os.environ.get(var, "")
        return os.pathsep.join([os.path.join(p, sub) for p in prefixes] + ([existing] if existing else []))
    return {
        "IGN_GAZEBO_RESOURCE_PATH": joined("IGN_GAZEBO_RESOURCE_PATH", "share"),
        "IGN_GAZEBO_SYSTEM_PLUGIN_PATH": joined("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "lib"),
    }


def launch_setup(context, *_a, **_k):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = moveit_config(ik=arg("ik"), sim="gz")
    urdf = subprocess.run(["xacro", os.path.join(DESC, "urdf", "rv8crl.urdf.xacro"), "sim:=gz"],
                          check=True, capture_output=True, text=True).stdout

    gz = ExecuteProcess(
        cmd=["ign", "gazebo", "-r", "-v", "3"] + (["-s"] if arg("headless") == "true" else [])
            + [arg("world")],
        output="screen", additional_env=gazebo_environment(),
    )
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": urdf, "use_sim_time": True}],
               remappings=[("/joint_states", FILTERED)])
    # ign_ros2_control publishes the gripper's mimic followers as "<joint>_mimic", which is not a name
    # in the model. This renames them; everything that reads joint states reads the renamed topic.
    joint_filter = Node(package="rv8crl_gazebo", executable="joint_state_filter", output="screen",
                        parameters=[{"input_topic": "/joint_states", "output_topic": FILTERED,
                                     "use_sim_time": True}])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "rv8crl"],
                 parameters=[{"use_sim_time": True}])

    def spawner(*names):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[*names, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "120"])

    jsb = spawner("joint_state_broadcaster")
    controllers = spawner("rv8crl_controller", "robotiq_gripper_controller")

    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      parameters=[config.to_dict(), {"use_sim_time": True}],
                      remappings=[("/joint_states", FILTERED)])
    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                condition=IfCondition(arg("rviz")),
                arguments=["-d", os.path.join(get_package_share_directory("rv8crl_moveit_config"),
                                              "rviz", "moveit.rviz")],
                parameters=[config.robot_description, config.robot_description_semantic,
                            config.robot_description_kinematics, config.planning_pipelines,
                            config.joint_limits, {"use_sim_time": True}],
                remappings=[("/joint_states", FILTERED)])
    task_args = ["--parts", arg("parts"), "--seed", arg("seed")]
    if arg("out"):
        task_args += ["--out", arg("out")]
    task = Node(package="rv8crl_tasks", executable="conveyor_cell", output="screen",
                condition=IfCondition(arg("run_task")), arguments=task_args,
                parameters=[config.to_dict(), {"use_sim_time": True}])

    return [
        gz, rsp, joint_filter, bridge_node(), spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[controllers])),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=[move_group, rviz, task])),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=doc) for n, d, doc in ARGS]
        + [OpaqueFunction(function=launch_setup)]
    )
