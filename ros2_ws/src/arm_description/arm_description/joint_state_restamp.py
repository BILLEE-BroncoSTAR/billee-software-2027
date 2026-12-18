"""Relay the arm's joint states to robot_state_publisher: every URDF joint, on the viewers' clock.

    ros2 run arm_description joint_state_restamp --ros-args -r __ns:=/arm               # real
    ros2 run arm_description joint_state_restamp --ros-args -r __ns:=/arm \
        -p use_sim_time:=true -p restamp:=true                                          # mode:=sim

Subscribes to joint_states (arm_bringup's arm.launch.py) and publishes on joint_states/full,
which the arm's robot_state_publisher reads with joint_states:=arm (arm_description.launch.py).

Missing joints. The driver reports only the axes it runs: with the RoboClaws unplugged (or not
answering), the wrist joints are left out of /arm/joint_states. robot_state_publisher then has no
transform past the last reported joint, so the end effector, the RealSense on it and every ArUco
marker and the keyboard it sees are cut off from base_link: nothing appears in Foxglove's 3D
view, and keyboard_node can't report the keyboard relative to the rover. Every movable joint of
the URDF (from robot_description, latched by robot_state_publisher) that a message lacks is
added at 0 rad, with a warning naming them: the camera is then placed as if those joints were at
zero, which is wrong by however far they really are from it.

No driver (`hold_after`, s, default 1.0; 0 = off). When the driver publishes nothing for
hold_after seconds (arm off, arm.launch.py not started or crashed), every URDF joint is
published at 5 Hz anyway, at its last known angle, or 0 (the zero pose) if the driver never
reported. So the arm is always drawn in RViz / Foxglove, from its URDF, instead of stopping at
its base. It is NOT live then: a warning says so when it starts, and the driver's own states
take over as soon as it publishes again. The camera, markers and keyboard are placed with those
held angles meanwhile.

Restamp (`restamp`, mode:=sim). The rover's TF runs on Gazebo's clock (/clock), and so do the
viewers, while the arm driver stays on the wall clock (it drives real time-based hardware). A
viewer can't join a wall-clock arm (~1.8e9 s) to odom (~100 s of sim time): the arm, the
RealSense and every marker vanish. With restamp, header.stamp = now() on this node's clock (sim
time with use_sim_time): when the angles arrived, within one driver cycle of when they were
measured. Without it the driver's stamps are kept, which keyboard_node's TF lookups at the
camera's stamps rely on.
"""

import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

MOVABLE = ("revolute", "continuous", "prismatic")


def movable_joints(urdf: str) -> list[str]:
    """The URDF's joints that robot_state_publisher needs a state for (mimic joints follow
    their leader, so they don't)."""
    root = ET.fromstring(urdf)
    return [j.get("name") for j in root.iter("joint")
            if j.get("type") in MOVABLE and j.find("mimic") is None]


def held_state(joints: list[str], last: dict[str, float]) -> JointState:
    """Every joint of `joints` at its last known angle (`last`), or 0."""
    return JointState(name=list(joints), position=[float(last.get(j, 0.0)) for j in joints])


def fill_missing(msg: JointState, joints: list[str]) -> list[str]:
    """Append every joint of `joints` that msg lacks, at 0; return their names."""
    have = set(msg.name)
    missing = [j for j in joints if j not in have]
    if not missing:
        return []
    n = len(msg.name)
    msg.name = list(msg.name) + missing
    # position always; velocity / effort only when the message carries them per joint
    msg.position = list(msg.position) + [0.0] * len(missing)
    if len(msg.velocity) == n:
        msg.velocity = list(msg.velocity) + [0.0] * len(missing)
    if len(msg.effort) == n:
        msg.effort = list(msg.effort) + [0.0] * len(missing)
    return missing


class JointStateRestamp(Node):

    def __init__(self):
        super().__init__("joint_state_restamp")
        self.restamp = bool(self.declare_parameter("restamp", False).value)
        self.fill = bool(self.declare_parameter("fill_missing", True).value)
        self.joints: list[str] = []
        self.pub = self.create_publisher(JointState, "joint_states/full", 10)
        self.create_subscription(JointState, "joint_states", self.on_joint_states, 10)
        self.create_subscription(
            String, "robot_description", self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._waiting_logged = False
        self._missing: list[str] = []
        self.hold_after = float(self.declare_parameter("hold_after", 1.0).value)
        self.last: dict[str, float] = {}      # joint -> last angle published
        self.last_time = None                 # when the driver last published (monotonic)
        self.holding = False
        self._start = time.monotonic()
        if self.hold_after > 0:
            self.create_timer(0.2, self.on_hold_timer)

    def on_description(self, msg: String):
        try:
            self.joints = movable_joints(msg.data)
        except ET.ParseError as e:
            self.get_logger().error(f"can't read robot_description: {e}")

    def on_joint_states(self, msg: JointState):
        if self.restamp:
            now = self.get_clock().now()
            if now.nanoseconds == 0:  # use_sim_time and no /clock yet: a 0 stamp poisons TF
                if not self._waiting_logged:
                    self.get_logger().info("joint states arriving, waiting for /clock")
                    self._waiting_logged = True
                return
            msg.header.stamp = now.to_msg()
        if self.fill and self.joints:
            missing = fill_missing(msg, self.joints)
            if missing != self._missing:
                self._missing = missing
                if missing:
                    self.get_logger().warning(
                        f"{', '.join(missing)} not in {self.resolve_topic_name('joint_states')} "
                        "(axis not running, e.g. RoboClaw unplugged): held at 0 rad so the "
                        "camera stays in TF, placed as if they were at 0")
                else:
                    self.get_logger().info("every joint reported again")
        self.last.update(zip(msg.name, msg.position))
        self.last_time = time.monotonic()
        if self.holding:
            self.holding = False
            self.get_logger().info("arm driver publishing again: joint states are live")
        self.pub.publish(msg)

    def on_hold_timer(self):
        """No driver for hold_after s: keep the arm drawn at its last known (or zero) pose."""
        if not self.joints:
            return
        since = self.last_time if self.last_time is not None else self._start
        if time.monotonic() - since < self.hold_after:
            return
        now = self.get_clock().now()
        if now.nanoseconds == 0:  # use_sim_time and no /clock yet
            return
        if not self.holding:
            self.holding = True
            where = "its last known pose" if self.last else "its zero pose (every joint 0)"
            self.get_logger().warning(
                f"no {self.resolve_topic_name('joint_states')} for {self.hold_after:g} s (arm "
                f"driver not running?): drawing the arm at {where}. NOT live")
        msg = held_state(self.joints, self.last)
        msg.header.stamp = now.to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(JointStateRestamp())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
