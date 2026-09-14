import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="false",
        description="Use Gazebo simulation clock when true")

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="true",
        description="Launch RViz2")

    use_fake_hardware_arg = DeclareLaunchArgument(
        "use_fake_hardware", default_value="true",
        description="Use fake hardware for testing without real robot")

    prefix_arg = DeclareLaunchArgument(
        "prefix", default_value="",
        description="Joint/link name prefix")

    # RV-8CRL Xacro — confirmed path and filename
    initial_positions_file = PathJoinSubstitution([
        FindPackageShare("melfa_description"),
        "config",
        "initial_positions_rv.yaml",
    ])

    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare("melfa_description"),
            "urdf", "rv8crl", "rv8crl.urdf.xacro",
        ]),
        " prefix:=",            LaunchConfiguration("prefix"),
        " use_fake_hardware:=", LaunchConfiguration("use_fake_hardware"),
        " use_sim:=",           LaunchConfiguration("use_sim_time"),
        " initial_positions_file:=",  initial_positions_file,
    ])

    robot_description_param = {
        "robot_description": robot_description_content,
        "use_sim_time":      LaunchConfiguration("use_sim_time"),
    }

    melfa_description_pkg = get_package_share_directory("melfa_description")
    rviz_config_file = os.path.join(melfa_description_pkg, "rviz", "rv8crl.rviz")

    # 1) Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description_param],
    )

    # 2) Joint State Publisher GUI
    #    Provides sliders for rv8crl_joint_1 ... rv8crl_joint_6
    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    # 3) RViz2 — set Fixed Frame to "world" after it opens
    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file] if os.path.exists(rviz_config_file) else [],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # Simstack integration — uncomment when ec_description is installed
    # from launch.actions import IncludeLaunchDescription
    # from launch.launch_description_sources import PythonLaunchDescriptionSource
    # simstack_pkg = get_package_share_directory("ec_description")
    # include_simstack = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(simstack_pkg, "launch", "display.launch.py")),
    #     launch_arguments={
    #         "use_sim_time": LaunchConfiguration("use_sim_time"),
    #     }.items(),
    # )

    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,
        use_fake_hardware_arg,
        prefix_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        # RViz2 delayed 2s so RSP finishes loading first
        TimerAction(period=2.0, actions=[rviz2_node]),
        # include_simstack,  # uncomment when ready
    ])
