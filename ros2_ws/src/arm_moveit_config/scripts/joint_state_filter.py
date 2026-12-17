#!/usr/bin/env python3
"""Pass move_group only the joints its model has: /arm/joint_states -> /arm/joint_states/moveit.

    ros2 run arm_moveit_config joint_state_filter.py --ros-args -r __ns:=/arm   (move_group.launch.py)

arm_bringup's joint_state_broadcaster also publishes joints the arm's URDF doesn't have (the end
effector motor), and this MoveIt (2.5) logs an error for each unknown joint in every message: 100
lines a second. This drops them and leaves everything else as it is. Unlike arm_description's
joint_state_restamp, it does NOT add missing joints at 0: if the RoboClaw axes aren't reporting,
move_group must see them missing (and refuse to plan) rather than plan from a made-up 0 rad.

The joints to keep are the movable joints of robot_description (the parameter, the same URDF as
move_group's).
"""

import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

MOVABLE = ("revolute", "continuous", "prismatic")


def model_joints(urdf):
    return {j.get("name") for j in ET.fromstring(urdf).iter("joint")
            if j.get("type") in MOVABLE and j.find("mimic") is None}


def keep_only(msg, keep):
    """msg with only the joints in `keep` (velocity / effort only when given per joint)."""
    idx = [i for i, n in enumerate(msg.name) if n in keep]
    if len(idx) == len(msg.name):
        return msg
    out = JointState(header=msg.header, name=[msg.name[i] for i in idx])
    for field in ("position", "velocity", "effort"):
        values = getattr(msg, field)
        if len(values) == len(msg.name):
            setattr(out, field, [values[i] for i in idx])
    return out


class JointStateFilter(Node):
    def __init__(self):
        super().__init__("joint_state_filter")
        urdf = self.declare_parameter("robot_description", "").value
        if not urdf:
            raise RuntimeError("joint_state_filter: no robot_description parameter")
        self.keep = model_joints(urdf)
        self.pub = self.create_publisher(JointState, "joint_states/moveit", 10)
        self.create_subscription(JointState, "joint_states", self.on_state, 10)
        self.get_logger().info(f"passing {sorted(self.keep)} to joint_states/moveit")

    def on_state(self, msg):
        self.pub.publish(keep_only(msg, self.keep))


def main():
    rclpy.init()
    node = None
    try:
        node = JointStateFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
