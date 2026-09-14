import os
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_spawn_controllers_launch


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
        .to_moveit_configs()
    )
    return generate_spawn_controllers_launch(moveit_config)