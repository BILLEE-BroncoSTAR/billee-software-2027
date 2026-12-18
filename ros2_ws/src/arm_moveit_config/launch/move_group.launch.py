"""MoveIt's move_group for the BILLEE arm, in /arm, driving arm_bringup's controllers.

    # with the arm running (arm.launch.py, real or mock) and its TF (arm_description):
    ros2 launch arm_moveit_config move_group.launch.py
    ros2 launch arm_moveit_config move_group.launch.py rviz:=true      # + RViz MotionPlanning

    # everything on a mock arm, no hardware: demo.launch.py

It plans for the group "arm" (arm_base_link -> arm_tcp_link, joint_arm_1..5) and executes
through /arm/arm_can_controller (P17/P20 axes) and /arm/arm_roboclaw_controller (RoboClaw axes)
with FollowJointTrajectory. Its state comes from /arm/joint_states, through joint_state_filter.py
(/arm/joint_states/moveit: the URDF's joints only).

The model (robot_description) is arm_description's arm_standalone.urdf.xacro, with the same
mount_* / camera_* / tcp_xyz arguments as arm_description.launch.py (pass the same values to
both), plus the rover's chassis, wheels and ZED as one collision body (rover_body), so plans keep
the arm off the rover. The controllers and joint speed limits come from arm_bringup's
arm_axes.yaml. See launch/moveit_common.py and docs/arm-moveit.md.

Interfaces (namespace /arm): the move_action action (MoveGroup), execute_trajectory,
plan_kinematic_path, compute_ik / compute_fk, check_state_validity, get_planning_scene;
monitored_planning_scene. RViz's MotionPlanning display needs its "Move Group Namespace" set to
/arm (rviz/moveit.rviz does).
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import moveit_common

# Defaults: empty = arm_standalone.urdf.xacro's own default (the same as arm_description's).
MOUNT_ARGS = {
    "parent": "Rover link the arm's base is fixed to (default base_link).",
    "mount_xyz": "Arm base in the parent link (m).",
    "mount_rpy": "Arm base orientation in the parent link (rad).",
    "camera_xyz": "D435i bottom screw in arm_tool_link (m).",
    "camera_rpy": "D435i orientation in arm_tool_link (rad).",
    "tcp_xyz": "Grabber tip (arm_tcp_link, the planning tip) in arm_tool_link (m).",
}


def _setup(context):
    lc = LaunchConfiguration
    use_sim_time = lc("use_sim_time").perform(context) == "true"
    mappings = {k: lc(k).perform(context) for k in MOUNT_ARGS}
    mappings["camera"] = lc("with_camera").perform(context)
    params, notes = moveit_common.moveit_parameters(
        mappings, lc("axes_file").perform(context) or None, use_sim_time)

    actions = [LogInfo(msg=f"[arm_moveit] WARNING: {n}") for n in notes]
    actions.append(Node(
        package="arm_moveit_config",
        executable="joint_state_filter.py",
        namespace=moveit_common.NAMESPACE,
        output="screen",
        parameters=[{"robot_description": params[0]["robot_description"],
                     "use_sim_time": use_sim_time}],
    ))
    actions.append(Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=moveit_common.NAMESPACE,
        output="screen",
        parameters=params,
        # Only the model's joints (joint_state_filter.py): MoveIt 2.5 logs an error per message
        # for every other joint arm_bringup publishes (the end effector motor).
        remappings=[("joint_states", "joint_states/moveit")],
    ))
    if lc("rviz").perform(context) == "true":
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            namespace=moveit_common.NAMESPACE,
            output="log",
            arguments=["-d", os.path.join(moveit_common.share(moveit_common.PACKAGE),
                                          "rviz", "moveit.rviz")],
            # The MotionPlanning display loads the model and the kinematics from its own node's
            # parameters, not from move_group's.
            parameters=[params[0], params[1], params[2], {"use_sim_time": use_sim_time}],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value="", description=d)
          for k, d in MOUNT_ARGS.items()],
        DeclareLaunchArgument("with_camera", default_value="true", choices=["true", "false"],
                              description="Include the D435i on the grabber (as collision too)."),
        DeclareLaunchArgument("axes_file", default_value="",
                              description="arm_bringup's arm_axes.yaml to take the controllers "
                              "and joint limits from (default: the installed one)."),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=_setup),
    ])
