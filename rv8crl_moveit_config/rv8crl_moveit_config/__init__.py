"""Single source of truth for the RV-8CRL MoveIt configuration.

Every launch file and headless tool builds its parameters through
``moveit_config()`` so the URDF, SRDF, kinematics and pipelines can never
diverge between entry points.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

PIPELINES = ["ompl", "pilz_industrial_motion_planner", "chomp"]


def moveit_config(ik: str = "kdl", collision: str = "generated", sim: str = "mock"):
    """Return MoveItConfigs for arm + gripper.

    :param ik: kinematics profile, selects config/kinematics_<ik>.yaml.
    :param collision: arm collision geometry (xacro argument): generated | hull | visual.
    :param sim: simulator the description is built for: mock | gz. MoveIt itself is indifferent - the
        two models differ only in the hardware plugin and the joint effort limits, neither of which it
        reads - but move_group and robot_state_publisher must be handed the same model as Gazebo, or
        the planning scene is describing a robot that is not the one being simulated.
    """
    description_share = Path(get_package_share_directory("rv8crl_description"))
    kinematics = f"config/kinematics_{ik}.yaml"
    return (
        MoveItConfigsBuilder("rv8crl", package_name="rv8crl_moveit_config")
        .robot_description(file_path=str(description_share / "urdf" / "rv8crl.urdf.xacro"),
                           mappings={"collision": collision, "sim": sim})
        .robot_description_semantic(file_path="config/rv8crl.srdf")
        .robot_description_kinematics(file_path=kinematics)
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=PIPELINES)
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .to_moveit_configs()
    )
