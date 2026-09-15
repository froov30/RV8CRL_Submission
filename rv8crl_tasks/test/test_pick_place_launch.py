"""Launch test: demo (mock hardware, no RViz) + N seeded pick-and-place runs.

  launch_test rv8crl_tasks/test/test_pick_place_launch.py runs:=20 seed:=0 out:=/tmp/task.csv

Passes only if every run succeeds (pick_place exits 0).
"""
import unittest

import launch_testing
import launch_testing.asserts
import pytest
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


@pytest.mark.launch_test
def generate_test_description():
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("rv8crl_moveit_config"), "launch", "demo.launch.py"])),
        launch_arguments={"use_rviz": "false", "ik": LaunchConfiguration("ik")}.items(),
    )
    task = Node(
        package="rv8crl_tasks", executable="pick_place", output="screen",
        arguments=["--runs", LaunchConfiguration("runs"), "--seed", LaunchConfiguration("seed"),
                   "--out", LaunchConfiguration("out")],
    )
    return LaunchDescription([
        DeclareLaunchArgument("runs", default_value="5"),
        DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("ik", default_value="kdl"),
        DeclareLaunchArgument("out", default_value="/tmp/rv8crl_task.csv"),
        demo,
        # pick_place itself waits for move_group; the delay only avoids log interleaving.
        TimerAction(period=3.0, actions=[task]),
        launch_testing.actions.ReadyToTest(),
    ]), {"task": task}


class TestPickPlace(unittest.TestCase):
    def test_task_finishes(self, proc_info, task):
        proc_info.assertWaitForShutdown(process=task, timeout=1800)


@launch_testing.post_shutdown_test()
class TestPickPlaceExit(unittest.TestCase):
    def test_all_runs_succeeded(self, proc_info, task):
        launch_testing.asserts.assertExitCodes(proc_info, process=task)
