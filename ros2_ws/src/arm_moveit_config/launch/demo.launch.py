"""MoveIt on a mock arm: no hardware, nothing else needed.

    ros2 launch arm_moveit_config demo.launch.py              # + RViz (needs a display)
    ros2 launch arm_moveit_config demo.launch.py rviz:=false  # headless

Starts, all in /arm:
  - arm_bringup's arm.launch.py can_interface:=mock roboclaw_port:=mock (ros2_control with the
    pxx mock backend and mock_components for the RoboClaws: the same controllers as the real arm)
  - arm_description's arm_description.launch.py joint_states:=arm (the arm's TF)
  - move_group.launch.py (and RViz with the MotionPlanning display)

In RViz: drag the marker at the grabber's tip (or pick "ready" / "home" under Goal State), then
Plan & Execute. The mock joints follow the plan, so the arm moves in TF and in Foxglove.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(pkg, name, **args):
    # Scoped: an included file's arguments (arm_description's rviz:=false) would otherwise
    # overwrite this file's (rviz) for the includes after it.
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), "launch", name)),
        launch_arguments=args.items())])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        _include("arm_bringup", "arm.launch.py", can_interface="mock", roboclaw_port="mock"),
        _include("arm_description", "arm_description.launch.py", joint_states="arm",
                 rviz="false"),
        _include("arm_moveit_config", "move_group.launch.py", rviz=LaunchConfiguration("rviz")),
    ])
