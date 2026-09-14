"""Visualise the RV-8CRL + 2F-85 model with joint sliders."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("rv8crl_description"), "urdf", "rv8crl.urdf.xacro"]
    )
    robot_description = {
        "robot_description": ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    }
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution(
                 [FindPackageShare("rv8crl_description"), "rviz", "view.rviz"])],
             condition=IfCondition(LaunchConfiguration("use_rviz"))),
    ])
