from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch.actions import LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.substitutions import FindPackageShare

import glob
import os
import sys
from ament_index_python.packages import get_package_prefix, get_package_share_directory

desc_share = get_package_share_directory("robot_description")
share_root = os.path.dirname(desc_share)
ign_ros2_control_plugin_path = os.path.join(
    get_package_prefix("ign_ros2_control"), "lib"
)

# Ignition/Gazebo GUI plugin dir, discovered from the active environment prefix
# instead of a hardcoded path. `ros2 launch` runs under the Pixi env's python, so
# sys.prefix is that env; fall back to CONDA_PREFIX. The ign-gazebo-<N> version is
# globbed so a Fortress point-release bump doesn't break this.
_env_prefix = os.environ.get("CONDA_PREFIX") or sys.prefix
_gui_plugin_dirs = sorted(
    glob.glob(os.path.join(_env_prefix, "lib", "ign-gazebo-*", "plugins", "gui"))
    + glob.glob(os.path.join(_env_prefix, "lib", "gz-sim-*", "plugins", "gui"))
)
_gui_plugin_path = _gui_plugin_dirs[-1] if _gui_plugin_dirs else ""

world_pkg = LaunchConfiguration("world_pkg")
world_models_path = PathJoinSubstitution([
    FindPackageShare(world_pkg), "gazebo", "models"
])

# environment variables required for GZ to render models properly
set_env = [
    SetEnvironmentVariable(
        "IGN_GAZEBO_MODEL_PATH", [share_root, os.pathsep, world_models_path]
    ),
    SetEnvironmentVariable(
        "IGN_GAZEBO_RESOURCE_PATH", [share_root, os.pathsep, world_models_path]
    ),
    SetEnvironmentVariable(
        "GZ_SIM_MODEL_PATH", [share_root, os.pathsep, world_models_path]
    ),
    SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", [share_root, os.pathsep, world_models_path]
    ),
    # Ignition Gazebo loads model system plugins from this path.  The control
    # plugin is supplied by the Pixi / ROS environment, not this workspace.
    SetEnvironmentVariable(
        "IGN_GAZEBO_SYSTEM_PLUGIN_PATH", ign_ros2_control_plugin_path
    ),
] + (
    # Only needed for the Ignition GUI's own side panels; skipped cleanly when the
    # dir can't be found (e.g. headless under xvfb).
    [
        SetEnvironmentVariable("IGN_GUI_PLUGIN_PATH", _gui_plugin_path),
        SetEnvironmentVariable("QML2_IMPORT_PATH", _gui_plugin_path),
    ]
    if _gui_plugin_path
    else []
)

declare_args = [
        DeclareLaunchArgument(
            "description_pkg",
            default_value="robot_description",
            description="Package that contains the robot URDF/Xacro in its share/ directory.",
        ),
        DeclareLaunchArgument(
            "xacro_file",
            default_value="urdf/robot.urdf.xacro",
            description="Path to the robot Xacro (relative to the description package share).",
        ),

        DeclareLaunchArgument(
            "world_file",
            default_value="worlds/gps_world.sdf",
            description="Path to the Gazebo world file (relative to the world package share).",
        ),
        DeclareLaunchArgument(
            "world_pkg",
            default_value="robot_description",
            description=(
                "Package that contains world_file and optional gazebo/models assets. "
                "Use chassis_bringup for the Mars worlds."
            ),
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Open the Gazebo window. false = server only (still needs an "
            "X display for the camera sensor, e.g. xvfb-run on the rover).",
        ),
        DeclareLaunchArgument("x", default_value="0.0", description="Spawn X (m)."),
        DeclareLaunchArgument("y", default_value="0.0", description="Spawn Y (m)."),
        DeclareLaunchArgument("z", default_value="0.2", description="Spawn Z (m)."),
        DeclareLaunchArgument("yaw", default_value="0.0", description="Spawn yaw (rad)."),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Also start RViz2 with the drivetrain view (viz.launch.py). "
            "Default false keeps the sim launch behaviour unchanged.",
        ),
        DeclareLaunchArgument(
            "foxglove",
            default_value="false",
            description="Also start the foxglove_bridge WebSocket server on :8765.",
        ),
        DeclareLaunchArgument(
            "joy_control",
            default_value="true",
            description="start the joystick control nodes alongside the sim",
        ),
        DeclareLaunchArgument(
            "navigation",
            default_value="true",
            description=(
                "Start the simulation localization (synthetic VIO, local + global EKF, navsat). "
                "The local EKF is the only odom -> base_footprint TF source and the global EKF "
                "the only map -> odom source, so the viewers' fixed frames need this. "
                "nav_mode needs it."
            ),
        ),
        DeclareLaunchArgument(
            "nav_mode",
            default_value="debug",
            choices=["off", "debug", "full"],
            description=(
                "Nav2 (navigation/launch/nav2.launch.py). debug = planner/controller servers "
                "and both costmaps, no goals (teleop debugging); full = the whole Nav2 stack, "
                "goals via NavigateToPose or /goal_pose; off = none. Needs navigation:=true."
            ),
        ),
        DeclareLaunchArgument(
            "cmd_mux",
            default_value="true",
            description=(
                "Route drive commands through twist_mux (config/twist_mux.yaml): joystick "
                "/cmd_vel_joy overrides Nav2 /cmd_vel. false = teleop drives "
                "diff_drive_controller directly (Nav2 then also does, and the two compete)."
            ),
        ),
        DeclareLaunchArgument(
            "odesc_shadow",
            default_value="false",
            description=(
                "Also run a namespaced ODESC controller manager against vCAN. It receives "
                "the same cmd_vel as Gazebo, so system can exercise CAN commands while Gazebo "
                "remains the physics plant. Requires tooling/can-up vcan0 first."
            ),
        ),
]


def _launch_description(ctx):
    description_pkg = LaunchConfiguration("description_pkg")
    xacro_file = LaunchConfiguration("xacro_file")
    world_pkg = LaunchConfiguration("world_pkg")
    world_file = LaunchConfiguration("world_file")
    # gui:=false -> server only, no Gazebo window. The server still renders the camera
    # sensor through GLX, so it still needs an X display (real or xvfb-run): the pixi
    # OGRE-Next build has no EGL, so --headless-rendering is not an option. Without a
    # usable display the render thread crashes and the sim never steps.
    gui = LaunchConfiguration("gui").perform(ctx).lower() in ("true", "1")

    # Entity Start Position
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")
    yaw = LaunchConfiguration("yaw")

    # select + published selected urdf to /robot_description
    xacro_path = PathJoinSubstitution([
        FindPackageShare(description_pkg),
        xacro_file,
    ])

    world_path = PathJoinSubstitution([
        FindPackageShare(world_pkg),
        world_file,
    ])
    robot_description = ParameterValue(
        Command(["xacro", " ",xacro_path]),
        value_type=str,
    )

    gazebo_params_file = PathJoinSubstitution([
        FindPackageShare("chassis_bringup"),
        "config",
        "gz_params.yaml"
    ])

    # launch gazebo sim
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            ])
        ),
        # gz launch always declares gz_args as a string and PathJoinSubstiution is lazily 
        # evaluated at runtime so  we must eval here to pass as a gz_arg
        launch_arguments={
            # world_file (default the GPS world) instead of main's hardcoded empty.sdf, plus
            # main's server-only mode (-s) when gui:=false.
            "gz_args": f"{'' if gui else '-s '}-r -v 4 {world_path.perform(ctx)}",
            "extra_gz_args": f"--ros-args --params-file {gazebo_params_file}",
            "on_exit_shutdown": "true",
        }.items(),
    )

    # This appends your description package share directory to the resource path.
    set_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            PathJoinSubstitution([FindPackageShare(description_pkg)]),
            os.pathsep,
            PathJoinSubstitution([FindPackageShare(world_pkg), "gazebo", "models"]),
        ],
    )

    # publish robot_description
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # Keep all Gazebo/ROS topic mappings in config files so node
    # can be maintained without changing this launch file.
    bridge_config = PathJoinSubstitution([
        FindPackageShare("chassis_bringup"),
        "config",
        "config.yaml",
    ])

    zed_bridge_config = PathJoinSubstitution([
        FindPackageShare("chassis_bringup"),
        "config",
        "zed_config.yaml",
    ])

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    zed_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": zed_bridge_config}],
        output="screen",
    )

    #Spawn the robot from /robot_description into Gazebo ---
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "BILLEE_BOT",
            "-topic", "robot_description",
            "-x", x, "-y", y, "-z", z,
            "-Y", yaw,
        ],
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "joint_state_broadcaster"]
    )

    # Opt-in viewers. rviz/foxglove default false -> this include adds nothing
    # unless asked, so the default sim launch graph is unchanged.
    viz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("chassis_bringup"), "launch", "viz.launch.py"
            ])
        ),
        launch_arguments={
            "rviz": LaunchConfiguration("rviz"),
            "foxglove": LaunchConfiguration("foxglove"),
            "use_sim_time": "true",
        }.items(),
    )

    # The navigation launch owns the synthetic VIO source, EKF, and the
    # lifecycle-managed local costmap.  It uses the same /clock and /gz/odom
    # bridged by this simulator launch.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("navigation"), "launch", "pose_estim.launch.py"
            ])
        ),
        launch_arguments={"use_sim": "true"}.items(),
        condition=IfCondition(LaunchConfiguration("navigation")),
    )

    # Nav2 in the sim: global costmap in map (global EKF), the Gazebo depth camera's cloud.
    nav_mode = LaunchConfiguration("nav_mode").perform(ctx)
    localization = LaunchConfiguration("navigation").perform(ctx).lower() in ("true", "1")
    nav2 = []
    if nav_mode != "off" and not localization:
        nav2 = [LogInfo(msg=(
            f"sim_gz.launch.py: nav_mode:={nav_mode} ignored, it needs navigation:=true "
            "(the EKFs publish the odom and map frames Nav2 uses)."))]
    elif nav_mode != "off":
        nav2_include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("navigation"), "launch", "nav2.launch.py"
                ])
            ),
            launch_arguments={
                "nav_mode": nav_mode,
                "use_sim_time": "true",
                "global_frame": "map",
                "cloud_topic": "/depth_cam/points",
            }.items(),
        )
        # Start Nav2 once the controller spawner exits, i.e. Gazebo is stepping and the drive
        # controllers are active. Started together with Gazebo's spawn and camera start-up, a
        # lifecycle change_state reply was occasionally lost and the lifecycle manager waited
        # forever (Humble has no timeout there); it also floods "waiting for transform".
        nav2 = [RegisterEventHandler(OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[LogInfo(msg="sim_gz.launch.py: controllers active, starting Nav2"),
                     nav2_include],
        ))]

    # Drive-command mux: the joystick (priority 100) overrides Nav2 (priority 10).
    cmd_mux = LaunchConfiguration("cmd_mux").perform(ctx).lower() in ("true", "1")
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare("chassis_bringup"), "config", "twist_mux.yaml"]),
            {"use_sim_time": True},
        ],
        remappings=[("cmd_vel_out", "/diff_drive_controller/cmd_vel_unstamped")],
        condition=IfCondition(LaunchConfiguration("cmd_mux")),
    )

    # A second, namespaced controller manager mirrors the command into the
    # ODESC/vCAN path. Gazebo remains authoritative for robot physics and TF.
    odesc_shadow = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("chassis_bringup"), "launch", "odesc_shadow.launch.py"
            ])
        ),
        launch_arguments={
            "description_pkg": description_pkg,
            "xacro_file": xacro_file,
            "can_interface": 'vcan0',
        }.items(),
        condition=IfCondition(LaunchConfiguration("odesc_shadow")),
    )

    # Start joystick teleoperation through its own package launch file.  Launch
    # substitutions are only resolved at runtime, so a Python ``if
    # LaunchConfiguration(...)`` would always be truthy; use a launch condition
    # instead so joy_control:=false reliably suppresses both nodes.
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("teleop"), "launch", "teleop.launch.py"
            ])
        ),
        launch_arguments={
            "cmd_vel_topic": "/cmd_vel_joy" if cmd_mux
            else "/diff_drive_controller/cmd_vel_unstamped",
        }.items(),
        condition=IfCondition(LaunchConfiguration("joy_control")),
    )

    return set_env + [
            set_resource_path,
            gz_sim_launch,
            gz_bridge,
            zed_gz_bridge,
            robot_state_publisher,
            spawn_entity,
            diff_drive_controller_spawner,
            teleop,
            odesc_shadow,
            navigation,
            twist_mux,
            *nav2,
            viz,
        ]

def generate_launch_description():
    #Must use an Opaque function because there are some lazily eval expressions that must be executed
    #beforehand because the args params for launch actions depend on them (world.sdf)
    #IMPORTANT: we must declare args before passing the OpaqueFunction or else it will
    #try to reference LaunchConfiguration objs that do not yet exist (havent been delcared)
    return LaunchDescription(declare_args + [
        OpaqueFunction(function=_launch_description)
    ])
