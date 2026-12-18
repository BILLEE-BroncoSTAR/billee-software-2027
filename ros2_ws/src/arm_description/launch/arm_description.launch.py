"""The arm's TF: robot_state_publisher for urdf/arm_standalone.urdf.xacro, in the /arm namespace.

    ros2 launch arm_description arm_description.launch.py                      # with arm.launch.py
    ros2 launch arm_description arm_description.launch.py joint_states:=zero   # bench, no arm
    ros2 launch arm_description arm_description.launch.py joint_states:=gui rviz:=true

It publishes base_link -> arm_base_link -> ... -> arm_tool_link -> arm_camera_mount ->
arm_cam_link from the joint angles on /arm/joint_states, so the RealSense (and every ArUco marker
and the keyboard it sees) is placed relative to the rover. The rover's own robot_state_publisher
(chassis_bringup) owns base_link's other children; the two trees meet at base_link.

joint_states:=
  arm   (default) the real joint angles, from arm_bringup's arm.launch.py (joint_state_broadcaster
        on /arm/joint_states), through joint_state_restamp (/arm/joint_states/full): a joint the
        driver leaves out (RoboClaw wrist unplugged) is held at 0 rad, with a warning, so the
        camera stays in TF. While the driver publishes nothing (not started, crashed, arm
        off), joint_state_restamp draws the arm anyway after 1 s: every joint at its last known
        angle, or the zero pose, with a warning that it isn't live (hold_after).
  zero  a joint_state_publisher holding every joint at 0 rad: TF works without the arm powered
        (bench tests of the camera). Do NOT use it with arm.launch.py running (two publishers).
  gui   joint_state_publisher_gui: sliders, to check the URDF and the camera mount by eye.

use_sim_time:=true (rover.launch.py mode:=sim): the arm's TF is stamped on the sim clock, like
the rover's, so viewers can place the arm in odom. With joint_states:=arm, joint_state_restamp
also restamps the driver's /arm/joint_states (wall clock) on the sim clock.

Mount offsets (placeholders until the arm is measured; see the xacro files). The defaults here
must match arm_standalone.urdf.xacro's, which arm_moveit_config's model uses:
  mount_xyz / mount_rpy    arm base on the rover, in base_link
  camera_xyz / camera_rpy  D435i bottom screw on the grabber, in arm_tool_link
  tcp_xyz                  the grabber's tip (MoveIt's end effector, arm_tcp_link), in arm_tool_link
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NAMESPACE = "arm"  # same as arm_bringup: /arm/joint_states, /arm/robot_description
# xacro arg -> launch argument. "camera" is "with_camera" here: an including launch's arguments
# reach this one (rover.launch.py's camera:= is the ZED mode, "cloud" etc.).
XACRO_ARGS = {"parent": "parent", "mount_xyz": "mount_xyz", "mount_rpy": "mount_rpy",
              "camera": "with_camera", "camera_xyz": "camera_xyz", "camera_rpy": "camera_rpy",
              "tcp_xyz": "tcp_xyz"}
JOINT_STATES = ("arm", "zero", "gui")


def _setup(context):
    lc = LaunchConfiguration
    xacro_cmd = ["xacro ", PathJoinSubstitution(
        [FindPackageShare("arm_description"), "urdf", "arm_standalone.urdf.xacro"])]
    for xacro_arg, launch_arg in XACRO_ARGS.items():
        xacro_cmd += [f" {xacro_arg}:=\"", lc(launch_arg), "\""]
    description = ParameterValue(Command(xacro_cmd), value_type=str)
    use_sim_time = lc("use_sim_time").perform(context) == "true"
    source = lc("joint_states").perform(context)
    # The arm driver's joint states go through joint_state_restamp: every URDF joint (the ones
    # the driver leaves out at 0), and on sim time restamped on the sim clock, so the arm's TF
    # joins the rover's (see joint_state_restamp.py). zero / gui publish every joint, on this
    # launch's clock, already.
    relay = source == "arm"

    actions = [Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=NAMESPACE,
        output="screen",
        # publish_frequency caps the moving joints' TF, counted in message time: the default
        # 20 Hz is 50 ms of sim time, ~360 ms of wall time with Gazebo at 0.14x real time on the
        # Jetson, and keyboard_node's lookups (and the arm in Foxglove) waited on it. 1000 Hz
        # lets every joint state through: the driver's rate (100 Hz) sets it.
        parameters=[{"robot_description": description, "use_sim_time": use_sim_time,
                     "publish_frequency": 1000.0}],
        remappings=[("joint_states", "joint_states/full")] if relay else [],
    )]
    if relay:
        actions.append(Node(
            package="arm_description",
            executable="joint_state_restamp",
            namespace=NAMESPACE,
            output="screen",
            parameters=[{"use_sim_time": use_sim_time, "restamp": use_sim_time}],
        ))
    if source in ("zero", "gui"):
        actions.append(Node(
            package="joint_state_publisher_gui" if source == "gui" else "joint_state_publisher",
            executable="joint_state_publisher_gui" if source == "gui" else "joint_state_publisher",
            namespace=NAMESPACE,
            output="screen",
            # 100 Hz, not the default 10: on sim time that's 1.4 Hz of wall time at the Jetson's
            # real-time factor, too slow for TF lookups at the camera's stamps.
            parameters=[{"use_sim_time": use_sim_time, "rate": 100}],
        ))
    if lc("rviz").perform(context) == "true":
        actions.append(Node(
            package="rviz2", executable="rviz2", output="screen",
            arguments=["-d", PathJoinSubstitution(
                [FindPackageShare("arm_description"), "rviz", "arm.rviz"])],
            parameters=[{"use_sim_time": use_sim_time}],
        ))
    return actions


def generate_launch_description():
    defaults = {
        "parent": ("base_link", "Rover link the arm's base is fixed to."),
        "mount_xyz": ("0.352 0 0.319", "Arm base in the parent link (m). ESTIMATE from the CAD."),
        "mount_rpy": ("0 0 0", "Arm base orientation in the parent link (rad). PLACEHOLDER."),
        "with_camera": ("true", "Add the D435i (arm_camera_mount -> arm_cam_link)."),
        "camera_xyz": ("0.076 0 0.055", "D435i bottom screw in arm_tool_link (m). PLACEHOLDER."),
        "tcp_xyz": ("0.153 0 0", "Grabber tip (arm_tcp_link) in arm_tool_link (m)."),
        "camera_rpy": ("0 0 0",
                       "D435i orientation in arm_tool_link (rad), x out of the lens. PLACEHOLDER."),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v, description=d)
          for k, (v, d) in defaults.items()],
        DeclareLaunchArgument("joint_states", default_value="arm", choices=list(JOINT_STATES),
                              description="arm = /arm/joint_states from arm.launch.py; zero = "
                              "hold every joint at 0; gui = sliders."),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              choices=["true", "false"]),
        OpaqueFunction(function=_setup),
    ])
