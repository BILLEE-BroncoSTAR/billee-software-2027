"""The MoveIt parameters for the BILLEE arm, shared by this package's launch files and scripts.

Not a launch file: move_group.launch.py and scripts/generate_collision_matrix.py import it.

Three things are generated here instead of being written down a second time:

  robot_description  arm_description's arm_standalone.urdf.xacro (the URDF the arm's
                     robot_state_publisher publishes TF from, with the same mount / camera / tcp
                     arguments) plus one link, `rover_body`, fixed to base_link, holding the
                     rover's collision geometry: every link of robot_description's rover URDF
                     below base_link (chassis, suspension, wheels at 0 rad, the ZED), placed where
                     the rover's URDF puts it. So the planner keeps the arm off the rover, and a
                     change to the rover's URDF reaches MoveIt without editing anything here.
  controllers        from arm_bringup's config/arm_axes.yaml: the pxx joints go to
                     arm_can_controller, the RoboClaw position-controlled joints to
                     arm_roboclaw_controller (both JointTrajectoryControllers in /arm). Joints
                     the URDF doesn't have (the end effector motor, the solenoid) are left out.
  joint limits       config/joint_limits.yaml, with max_velocity / max_acceleration replaced by
                     arm_axes.yaml's limits.max_velocity / limits.max_acceleration where set.
"""

import math
import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory

PACKAGE = "arm_moveit_config"
NAMESPACE = "arm"  # arm_bringup's: /arm/controller_manager, /arm/joint_states
GROUP = "arm"
ROVER_LINK = "rover_body"
# arm_standalone.urdf.xacro's arguments (same names as arm_description.launch.py's launch
# arguments, apart from with_camera there).
XACRO_ARGS = ("parent", "mount_xyz", "mount_rpy", "camera", "camera_xyz", "camera_rpy", "tcp_xyz")


def share(pkg):
    return get_package_share_directory(pkg)


def xacro_to_xml(path, mappings=None):
    import xacro  # ros-humble-xacro

    return xacro.process_file(path, mappings=mappings or {}).toxml()


# --- rover collision body ---------------------------------------------------------------------

def _rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _matrix_rpy(m):
    p = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(p)) < 1e-9:  # gimbal lock: put all of the yaw in roll
        return math.atan2(-m[1][2], m[1][1]), p, 0.0
    return math.atan2(m[2][1], m[2][2]), p, math.atan2(m[1][0], m[0][0])


def _pose(origin):
    """<origin> -> (R, t), identity when absent."""
    xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None
                              else "0 0 0").split()]
    rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None
                              else "0 0 0").split()]
    return _rpy_matrix(*rpy), xyz


def _compose(a, b):
    (ra, ta), (rb, tb) = a, b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    t = [ta[i] + sum(ra[i][k] * tb[k] for k in range(3)) for i in range(3)]
    return r, t


def rover_collision_link(rover_urdf, root="base_link"):
    """<link name=rover_body> whose <collision>s are those of every link below `root` in the
    rover's URDF (or its <visual> geometry when a link has no collision, e.g. the ZED), in
    `root`'s frame. Movable joints are taken at 0, so the wheels are where the URDF draws them."""
    robot = ET.fromstring(rover_urdf)
    links = {link.get("name"): link for link in robot.findall("link")}
    if root not in links:
        raise RuntimeError(f"rover URDF has no link {root!r}")
    children = {}
    for joint in robot.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)

    out = ET.Element("link", {"name": ROVER_LINK})
    stack = [(root, ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0]))]
    while stack:
        name, pose = stack.pop()
        link = links[name]
        elements = link.findall("collision") or link.findall("visual")
        for el in elements:
            geometry = el.find("geometry")
            if geometry is None:
                continue
            r, t = _compose(pose, _pose(el.find("origin")))
            col = ET.SubElement(out, "collision", {"name": name})
            ET.SubElement(col, "origin", {
                "xyz": " ".join(f"{v:.6f}" for v in t),
                "rpy": " ".join(f"{v:.6f}" for v in _matrix_rpy(r))})
            col.append(geometry)
        for joint in children.get(name, []):
            stack.append((joint.find("child").get("link"),
                          _compose(pose, _pose(joint.find("origin")))))
    if not len(out):
        raise RuntimeError("rover URDF: no geometry below base_link")
    return out


def robot_description(mappings=None, rover=True):
    """The arm's URDF as robot_state_publisher has it, plus the rover's collision body."""
    mappings = {k: v for k, v in (mappings or {}).items() if v != ""}
    arm = ET.fromstring(xacro_to_xml(
        os.path.join(share("arm_description"), "urdf", "arm_standalone.urdf.xacro"), mappings))
    if rover:
        parent = mappings.get("parent", "base_link")
        rover_urdf = xacro_to_xml(
            os.path.join(share("robot_description"), "urdf", "robot.urdf.xacro"),
            {"use_sim": "false"})
        arm.append(rover_collision_link(rover_urdf, parent))
        joint = ET.SubElement(arm, "joint", {"name": f"{ROVER_LINK}_joint", "type": "fixed"})
        ET.SubElement(joint, "parent", {"link": parent})
        ET.SubElement(joint, "child", {"link": ROVER_LINK})
    return ET.tostring(arm, encoding="unicode")


def urdf_joints(urdf):
    """Movable joint name -> type, in URDF order."""
    return {j.get("name"): j.get("type") for j in ET.fromstring(urdf).findall("joint")
            if j.get("type") in ("revolute", "continuous", "prismatic")}


# --- arm_axes.yaml: controllers and joint limits -------------------------------------------------

def load_axes(path=None):
    path = path or os.path.join(share("arm_bringup"), "config", "arm_axes.yaml")
    with open(path) as f:
        return (yaml.safe_load(f) or {}).get("axes") or []


def controllers(axes, joints):
    """moveit_simple_controller_manager parameters for the URDF's `joints`, and notes."""
    groups, notes = {}, []
    for axis in axes:
        name = axis.get("joint")
        if name not in joints:
            continue
        if axis.get("driver") == "pxx":
            groups.setdefault("arm_can_controller", []).append(name)
        elif axis.get("driver") == "roboclaw" and axis.get("output", "motor") == "motor":
            if axis.get("control", "velocity") == "position":
                groups.setdefault("arm_roboclaw_controller", []).append(name)
            else:
                notes.append(f"{name}: RoboClaw in velocity control has no trajectory "
                             "controller; MoveIt can plan for it but not move it")
    missing = [j for j in joints if not any(j in g for g in groups.values())]
    if missing:
        notes.append(f"no controller for {missing}: plans that move them can't be executed")
    params = {
        "moveit_controller_manager":
            "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {"controller_names": list(groups)},
    }
    for controller, names in groups.items():
        params["moveit_simple_controller_manager"][controller] = {
            "type": "FollowJointTrajectory",
            "action_ns": "follow_joint_trajectory",
            "default": True,
            "joints": names,
        }
    return params, notes


def joint_limits(axes, path=None):
    path = path or os.path.join(share(PACKAGE), "config", "joint_limits.yaml")
    with open(path) as f:
        limits = yaml.safe_load(f)
    for axis in axes:
        entry = limits.get("joint_limits", {}).get(axis.get("joint"))
        if entry is None:
            continue
        axis_limits = axis.get("limits") or {}
        for key in ("max_velocity", "max_acceleration"):
            if axis_limits.get(key) is not None:
                entry[f"has_{key[4:]}_limits"] = True
                entry[key] = float(axis_limits[key])
    return limits


# --- everything move_group (and RViz's MotionPlanning display) needs -----------------------------

def moveit_parameters(mappings=None, axes_file=None, use_sim_time=False):
    """-> (list of parameter dicts for move_group, notes to log)."""
    cfg = share(PACKAGE)
    urdf = robot_description(mappings)
    joints = urdf_joints(urdf)
    axes = load_axes(axes_file)
    controller_params, notes = controllers(axes, joints)
    unlimited = [j for j, t in joints.items() if t == "continuous"]
    if unlimited:
        notes.append(
            f"{', '.join(unlimited)} have no position limits in the URDF (continuous): MoveIt may "
            "plan full turns through the cables. Set both limits on each joint in Fusion and "
            "re-run arm_description's import_urdf (docs/arm-moveit.md).")

    with open(os.path.join(cfg, "config", "billee_arm.srdf")) as f:
        srdf = f.read()
    with open(os.path.join(cfg, "config", "kinematics.yaml")) as f:
        kinematics = yaml.safe_load(f)
    with open(os.path.join(cfg, "config", "trajectory_execution.yaml")) as f:
        execution = yaml.safe_load(f)
    # OMPL with moveit_configs_utils' defaults (its default_configs/), as MoveItConfigsBuilder
    # would load them; the builder itself warns about every file this package doesn't have.
    defaults = os.path.join(share("moveit_configs_utils"), "default_configs")
    ompl = {}
    for name in ("ompl_planning.yaml", "ompl_defaults.yaml"):
        with open(os.path.join(defaults, name)) as f:
            ompl.update(yaml.safe_load(f))
    pipelines = {"planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl",
                 "ompl": ompl}
    return [
        {"robot_description": urdf, "robot_description_semantic": srdf},
        {"robot_description_kinematics": kinematics},
        {"robot_description_planning": joint_limits(axes)},
        pipelines,
        execution,
        controller_params,
        {
            "publish_planning_scene": True,
            "publish_geometry_updates": True,
            "publish_state_updates": True,
            "publish_transforms_updates": True,
            "publish_robot_description": False,
            "publish_robot_description_semantic": False,
            "use_sim_time": use_sim_time,
        },
    ], notes
