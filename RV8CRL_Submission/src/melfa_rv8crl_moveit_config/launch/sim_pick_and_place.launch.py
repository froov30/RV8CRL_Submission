"""
sim_pick_and_place.launch.py
-----------------------------
One-command launch for the full RV-8CRL Gazebo pick-and-place simulation.

What it starts:
  1. Ignition Gazebo with pick_and_place_world.sdf
  2. Robot State Publisher  (URDF → /tf)
  3. ros_gz_bridge          (/clock, /joint_states)
  4. gz entity creator      (spawns the robot into Gazebo)
  5. Controller spawners (joint_state_broadcaster, rv8crl_controller,
     robotiq_gripper_controller)  — controllers are managed by
     ign_ros2_control inside Gazebo, NOT a standalone ros2_control_node
  6. move_group             (MoveIt 2 planner)
  7. mimic_joint_publisher  (fills passive gripper joints)
  8. RViz2                  (MoveIt motion-planning panel)

Usage:
  source install/setup.bash
  ros2 launch melfa_rv8crl_moveit_config sim_pick_and_place.launch.py

Then in a second terminal, once everything is ready (~15 s):
  ros2 run melfa_rv8crl_moveit_config pick_and_place.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # ── Declare arguments ──────────────────────────────────────────────────
    declared_args = [
        DeclareLaunchArgument(
            "start_rviz", default_value="true",
            description="Launch RViz2 with MoveIt panel"),
        DeclareLaunchArgument(
            "gz_verbose", default_value="3",
            description="Gazebo verbosity level (0-4)"),
    ]

    start_rviz = LaunchConfiguration("start_rviz")
    gz_verbose  = LaunchConfiguration("gz_verbose")

    # ── Package paths ───────────────────────────────────────────────────────
    melfa_desc_pkg     = get_package_share_directory("melfa_description")
    melfa_bringup_pkg  = get_package_share_directory("melfa_bringup")
    moveit_config_pkg  = get_package_share_directory("melfa_rv8crl_moveit_config")
    robotiq_desc_pkg   = get_package_share_directory("robotiq_description")

    world_file       = os.path.join(melfa_desc_pkg, "worlds", "pick_and_place_world.sdf")
    bridge_yaml      = os.path.join(melfa_bringup_pkg, "config", "ros_gz_bridge.yaml")
    controllers_yaml = os.path.join(melfa_desc_pkg, "config", "rv8crl_controllers.yaml")
    initial_pos_file = os.path.join(melfa_desc_pkg, "config", "initial_positions_rv.yaml")

    # ── Environment: tell Ignition where to find package:// meshes ────────
    # Ignition resolves package:// URIs via IGN_GAZEBO_RESOURCE_PATH.
    # We need the parent of each package's share dir so that
    # package://robotiq_description/meshes/... resolves correctly.
    ign_resource_path = os.path.dirname(robotiq_desc_pkg)  # …/install/share
    set_ign_resource = SetEnvironmentVariable(
        "IGN_GAZEBO_RESOURCE_PATH",
        ign_resource_path + ":" + os.environ.get("IGN_GAZEBO_RESOURCE_PATH", ""),
    )

    # ── MoveIt config (loaded once, shared by move_group + rviz) ──────────
    moveit_config = (
        MoveItConfigsBuilder("rv8crl_with_gripper",
                             package_name="melfa_rv8crl_moveit_config")
        .robot_description(
            file_path="config/rv8crl.urdf.xacro",
            mappings={
                "use_fake_hardware": "false",
                "use_sim":           "true",
                "gripper_prefix":    "gripper_",
            },
        )
        .robot_description_semantic(file_path="config/rv8crl.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner", "chomp"]
        )
        .to_moveit_configs()
    )

    # ── Robot description for RSP (same xacro, sim=true) ──────────────────
    # The `prefix` arg has a default of "" in the xacro file, so we don't
    # pass it explicitly (it defaults to empty string which is correct).
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare("melfa_description"),
            "urdf", "rv8crl", "rv8crl_with_gripper.urdf.xacro",
        ]),
        " use_fake_hardware:=false",
        " use_sim:=true",
        " gripper_prefix:=gripper_",
        " simulation_controllers:=", controllers_yaml,
    ])
    robot_description = {"robot_description": robot_description_content,
                         "use_sim_time": True}

    # ── 1. Ignition Gazebo ─────────────────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={
            "gz_args": ["-r -v ", gz_verbose, " ", world_file],
        }.items(),
    )

    # ── 2. Robot State Publisher ───────────────────────────────────────────
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ── 3. ros_gz_bridge ──────────────────────────────────────────────────
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{
            "config_file": bridge_yaml,
            "qos_overrides./tf_static.publisher.durability": "transient_local",
            "use_sim_time": True,
        }],
        output="screen",
    )

    # ── 4. Spawn robot in Gazebo ──────────────────────────────────────────
    gz_spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name",   "rv8crl",
            "-allow_renaming", "true",
        ],
    )

    # ── 5. Controller spawners ────────────────────────────────────────────
    # NOTE: When use_sim:=true, rv8crl.urdf.xacro includes the
    # IgnitionROS2ControlPlugin which starts its own controller_manager
    # inside Gazebo. We do NOT launch a separate ros2_control_node.
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rv8crl_controller", "-c", "/controller_manager"],
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["robotiq_gripper_controller", "-c", "/controller_manager"],
    )

    # Delay arm + gripper spawners until joint_state_broadcaster is active
    delay_arm_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=jsb_spawner,
            on_exit=[arm_spawner, gripper_spawner],
        )
    )

    # ── 6. MoveIt move_group ──────────────────────────────────────────────
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
        arguments=["--ros-args", "--log-level", "info"],
    )

    # ── 7. Mimic joint publisher ─────────────────────────────────────────
    mimic_pub = Node(
        package="melfa_description",
        executable="mimic_joint_publisher.py",
        name="mimic_joint_publisher",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ── 8. RViz2 with MoveIt ─────────────────────────────────────────────
    rviz_config = os.path.join(moveit_config_pkg, "rviz", "moveit.rviz")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": True},
        ],
        condition=IfCondition(start_rviz),
    )

    # Delay RViz until arm controller is active
    delay_rviz = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_spawner,
            on_exit=[TimerAction(period=2.0, actions=[rviz])],
        )
    )

    return LaunchDescription(declared_args + [
        # Set Ignition resource path FIRST so meshes resolve
        set_ign_resource,
        gz_sim,
        rsp,
        gz_bridge,
        # Delay robot spawn to let Gazebo start
        TimerAction(period=4.0, actions=[gz_spawn_robot]),
        # Delay controller spawners to let ign_ros2_control plugin load
        TimerAction(period=8.0, actions=[jsb_spawner]),
        delay_arm_after_jsb,
        move_group,
        mimic_pub,
        delay_rviz,
    ])
