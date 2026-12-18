#!/usr/bin/env python3
"""Regenerate the SRDF's <disable_collisions> block, like the MoveIt setup assistant does.

    ros2 launch arm_moveit_config demo.launch.py rviz:=false      # in another shell
    ros2 run arm_moveit_config generate_collision_matrix.py --write src/arm_moveit_config/config/billee_arm.srdf

Asks the running move_group (/arm/check_state_validity) which pairs of links touch in random arm
poses, and disables collision checking for the pairs that can't tell a good plan from a bad one:

  Adjacent  a link and its nearest ancestor with geometry (they touch at their joint)
  Default   the pair touches at home (every joint 0), where the arm sits in the CAD
  Always    the pair touches in at least --always of the samples
  Never     the pair never touched in --samples random poses: checking it only costs time

Every other pair stays checked. Run it after a new arm URDF or rover URDF; the move_group it
queries must be running the SRDF of the same model (any disable block: only the links matter).
Without --write it prints the block. Joint values are sampled uniformly within each joint's
limits (continuous joints: -pi..pi), as the setup assistant does.
"""

import argparse
import itertools
import os
import random
import re
import sys
import xml.etree.ElementTree as ET

import rclpy
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState

BEGIN = "<!-- BEGIN GENERATED disable_collisions (scripts/generate_collision_matrix.py) -->"
END = "<!-- END GENERATED disable_collisions -->"


def _moveit_common():
    from ament_index_python.packages import get_package_share_directory

    sys.path.insert(0, os.path.join(get_package_share_directory("arm_moveit_config"), "launch"))
    import moveit_common

    return moveit_common


def geometry_links_and_adjacent(urdf):
    robot = ET.fromstring(urdf)
    has_geometry = {link.get("name") for link in robot.findall("link")
                    if link.find("collision") is not None}
    parent = {j.find("child").get("link"): j.find("parent").get("link")
              for j in robot.findall("joint")}
    adjacent = set()
    for link in has_geometry:
        up = parent.get(link)
        while up is not None and up not in has_geometry:
            up = parent.get(up)
        if up is not None:
            adjacent.add(frozenset((link, up)))
    return sorted(has_geometry), adjacent


def joint_bounds(urdf):
    bounds = {}
    for j in ET.fromstring(urdf).findall("joint"):
        kind = j.get("type")
        if kind == "continuous":
            bounds[j.get("name")] = (-3.14159265, 3.14159265)
        elif kind in ("revolute", "prismatic"):
            limit = j.find("limit")
            bounds[j.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))
    return bounds


class Checker:
    def __init__(self, node, service, group):
        self.node, self.group = node, group
        self.client = node.create_client(GetStateValidity, service)
        if not self.client.wait_for_service(timeout_sec=20.0):
            raise SystemExit(f"{service} isn't there: start move_group first (demo.launch.py)")

    def pairs(self, names, values):
        req = GetStateValidity.Request()
        req.robot_state = RobotState(joint_state=JointState(name=names, position=values))
        req.group_name = self.group
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        res = future.result()
        if res is None:
            raise SystemExit("check_state_validity timed out")
        return {frozenset((c.contact_body_1, c.contact_body_2)) for c in res.contacts}


def block(reasons):
    lines = [BEGIN]
    for pair, reason in sorted(reasons.items(), key=lambda kv: sorted(kv[0])):
        a, b = sorted(pair)
        lines.append(f'  <disable_collisions link1="{a}" link2="{b}" reason="{reason}"/>')
    lines.append(f"  {END}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--samples", type=int, default=10000)
    ap.add_argument("--always", type=float, default=0.95,
                    help="fraction of samples a pair must touch in to count as Always")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--service", default="/arm/check_state_validity")
    ap.add_argument("--write", metavar="SRDF", help="replace the generated block in this file")
    args = ap.parse_args()

    urdf = _moveit_common().robot_description()
    links, adjacent = geometry_links_and_adjacent(urdf)
    bounds = joint_bounds(urdf)
    names = list(bounds)

    rclpy.init()
    node = rclpy.create_node("generate_collision_matrix")
    checker = Checker(node, args.service, "")
    default = checker.pairs(names, [0.0] * len(names))
    rng = random.Random(args.seed)
    counts = {}
    for i in range(args.samples):
        values = [rng.uniform(*bounds[n]) for n in names]
        for pair in checker.pairs(names, values):
            counts[pair] = counts.get(pair, 0) + 1
        if (i + 1) % 1000 == 0:
            print(f"  {i + 1}/{args.samples} samples", file=sys.stderr)
    node.destroy_node()
    rclpy.shutdown()

    reasons = {}
    for pair in map(frozenset, itertools.combinations(links, 2)):
        if pair in adjacent:
            reasons[pair] = "Adjacent"
        elif pair in default:
            reasons[pair] = "Default"
        elif counts.get(pair, 0) >= args.always * args.samples:
            reasons[pair] = "Always"
        elif pair not in counts:
            reasons[pair] = "Never"
    checked = [sorted(p) for p in map(frozenset, itertools.combinations(links, 2))
               if p not in reasons]
    text = block(reasons)
    print(f"{len(links)} links with geometry, {len(reasons)} pairs disabled, "
          f"{len(checked)} checked:", file=sys.stderr)
    for a, b in checked:
        print(f"  checked: {a} - {b} (touched in "
              f"{counts.get(frozenset((a, b)), 0)}/{args.samples})", file=sys.stderr)

    if not args.write:
        print(text)
        return 0
    with open(args.write) as f:
        srdf = f.read()
    pattern = re.compile(re.escape(BEGIN) + r".*?" + re.escape(END), re.DOTALL)
    if not pattern.search(srdf):
        raise SystemExit(f"{args.write}: no generated block ({BEGIN} ... {END})")
    with open(args.write, "w") as f:
        f.write(pattern.sub(lambda _: text, srdf))
    print(f"wrote {args.write}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
