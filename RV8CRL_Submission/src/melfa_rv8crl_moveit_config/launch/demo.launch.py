import os
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(
            "rv8crl_with_gripper",
            package_name="melfa_rv8crl_moveit_config"
        )
        .robot_description(
            file_path="config/rv8crl.urdf.xacro",
            mappings={
                "use_fake_hardware": "true",
                "gripper_prefix":    "gripper_",
            }
        )
        .robot_description_semantic(file_path="config/rv8crl.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner", "chomp"]
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .to_moveit_configs()
    )

    demo = generate_demo_launch(moveit_config)

    # Mimic joint publisher — required for Humble fake hardware
    # fake_components/GenericSystem does NOT compute mimic joints
    mimic_publisher = Node(
        package="melfa_description",
        executable="mimic_joint_publisher.py",
        name="mimic_joint_publisher",
        output="screen",
    )

    # Spawn the gripper controller so MoveIt can send gripper commands
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "robotiq_gripper_controller",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    demo.add_action(mimic_publisher)
    demo.add_action(gripper_controller_spawner)
    return demo