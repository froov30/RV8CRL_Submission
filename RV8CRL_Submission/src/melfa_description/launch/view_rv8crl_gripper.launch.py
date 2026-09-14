from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('prefix',            default_value=''),
        DeclareLaunchArgument('gripper_prefix',    default_value='gripper_'),
        DeclareLaunchArgument('use_fake_hardware', default_value='true'),
        DeclareLaunchArgument('use_sim',           default_value='false'),
    ]

    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('melfa_description'),
            'urdf', 'rv8crl', 'rv8crl_with_gripper.urdf.xacro',
        ]),
        ' prefix:=',            LaunchConfiguration('prefix'),
        ' gripper_prefix:=',    LaunchConfiguration('gripper_prefix'),
        ' use_fake_hardware:=', LaunchConfiguration('use_fake_hardware'),
        ' use_sim:=',           LaunchConfiguration('use_sim'),
    ])

    robot_description = {'robot_description': robot_description_content}

    rviz_config = PathJoinSubstitution([
        FindPackageShare('melfa_description'), 'rviz', 'rv8crl.rviz'
    ])

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    jsp_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen',
        parameters=[robot_description],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
    )

    mimic = Node(
        package='melfa_description',
        executable='mimic_joint_publisher.py',
        name='mimic_joint_publisher',
        output='screen',
    )

    return LaunchDescription(declared_arguments + [
        rsp,
        jsp_gui,
        mimic,
        TimerAction(period=2.0, actions=[rviz]),
    ])