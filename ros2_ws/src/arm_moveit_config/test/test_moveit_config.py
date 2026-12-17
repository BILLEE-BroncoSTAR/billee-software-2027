"""arm_moveit_config: the generated model, controllers and limits, and the SRDF against the URDF.

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pixi run python -m pytest -q src/arm_moveit_config/test

The tests that build the full model need the workspace built (arm_description, robot_description
and arm_bringup installed); they're skipped otherwise.
"""

import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PKG, "launch"))
sys.path.insert(0, os.path.join(PKG, "scripts"))
import moveit_common as mc
from joint_state_filter import keep_only, model_joints

ROVER = """<robot name="r">
  <link name="base_footprint"><collision><geometry><box size="9 9 9"/></geometry></collision></link>
  <link name="base_link">
    <collision><origin xyz="1 0 0" rpy="0 0 1.5707963"/><geometry><box size="1 2 3"/></geometry>
    </collision>
  </link>
  <link name="wheel"><visual><geometry><cylinder radius="0.1" length="0.05"/></geometry></visual></link>
  <link name="empty"/>
  <joint name="foot" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
  <joint name="w" type="continuous"><origin xyz="0 0.5 0" rpy="0 0 1.5707963"/>
    <parent link="base_link"/><child link="wheel"/><axis xyz="0 1 0"/></joint>
  <joint name="e" type="fixed"><parent link="wheel"/><child link="empty"/></joint>
</robot>"""


def _xyz_rpy(el):
    o = el.find("origin")
    return ([float(v) for v in o.get("xyz").split()], [float(v) for v in o.get("rpy").split()])


def test_rover_collision_link_places_geometry_in_base_link():
    link = mc.rover_collision_link(ROVER)
    assert link.get("name") == "rover_body"
    by_name = {c.get("name"): c for c in link.findall("collision")}
    # base_footprint is above base_link: left out; the wheel has only a visual: used as collision
    assert set(by_name) == {"base_link", "wheel"}
    xyz, rpy = _xyz_rpy(by_name["base_link"])
    assert xyz == pytest.approx([1, 0, 0]) and rpy == pytest.approx([0, 0, math.pi / 2])
    xyz, rpy = _xyz_rpy(by_name["wheel"])
    assert xyz == pytest.approx([0, 0.5, 0]) and rpy == pytest.approx([0, 0, math.pi / 2])
    assert by_name["wheel"].find("geometry/cylinder") is not None


def test_rpy_round_trip():
    for rpy in ((0.1, -0.4, 2.0), (-2.5, 0.3, -1.0), (0.0, 0.0, math.pi)):
        back = mc._matrix_rpy(mc._rpy_matrix(*rpy))
        for row_back, row in zip(mc._rpy_matrix(*back), mc._rpy_matrix(*rpy)):
            assert row_back == pytest.approx(row)


AXES = [
    {"joint": "joint_arm_1", "driver": "pxx", "limits": {"max_velocity": 0.2}},
    {"joint": "joint_arm_4", "driver": "roboclaw", "control": "position",
     "limits": {"max_velocity": 9.5, "max_acceleration": 35.0}},
    {"joint": "joint_arm_5", "driver": "roboclaw", "control": "velocity", "limits": {}},
    {"joint": "end_effector", "driver": "roboclaw", "control": "position"},
    {"joint": "solenoid", "driver": "roboclaw", "output": "duty"},
]


def test_controllers_from_axes():
    params, notes = mc.controllers(AXES, ["joint_arm_1", "joint_arm_4", "joint_arm_5", "joint_x"])
    scm = params["moveit_simple_controller_manager"]
    assert scm["controller_names"] == ["arm_can_controller", "arm_roboclaw_controller"]
    assert scm["arm_can_controller"]["joints"] == ["joint_arm_1"]
    # end_effector isn't in the URDF: not MoveIt's to move
    assert scm["arm_roboclaw_controller"]["joints"] == ["joint_arm_4"]
    assert scm["arm_roboclaw_controller"]["action_ns"] == "follow_joint_trajectory"
    assert any("joint_arm_5" in n and "velocity" in n for n in notes)
    assert any("joint_x" in n for n in notes)


def test_joint_limits_from_axes():
    limits = mc.joint_limits(AXES, os.path.join(PKG, "config", "joint_limits.yaml"))
    j = limits["joint_limits"]
    assert j["joint_arm_1"]["max_velocity"] == 0.2
    assert j["joint_arm_1"]["max_acceleration"] == 0.5         # file's fallback, not in AXES
    assert j["joint_arm_4"]["max_velocity"] == 9.5
    assert j["joint_arm_4"]["max_acceleration"] == 35.0
    assert j["joint_arm_5"]["max_velocity"] == 1.0              # limits: {} keeps the file's


def test_joint_state_filter_keeps_model_joints_only():
    from sensor_msgs.msg import JointState

    keep = model_joints('<robot><joint name="a" type="revolute"/><joint name="b" type="fixed"/>'
                        '<joint name="c" type="continuous"/></robot>')
    assert keep == {"a", "c"}
    msg = JointState(name=["c", "x", "a"], position=[1.0, 2.0, 3.0], velocity=[0.1, 0.2, 0.3])
    out = keep_only(msg, keep)
    assert out.name == ["c", "a"] and list(out.position) == [1.0, 3.0]
    assert list(out.velocity) == pytest.approx([0.1, 0.3]) and list(out.effort) == []
    missing = keep_only(JointState(name=["a"], position=[0.5]), keep)   # c is NOT made up
    assert missing.name == ["a"]


# --- the real model ------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def urdf():
    try:
        return mc.robot_description()
    except Exception as e:  # noqa: BLE001 (PackageNotFoundError, or xacro missing a package)
        pytest.skip(f"workspace not built: {e}")


@pytest.fixture(scope="module")
def srdf():
    return ET.parse(os.path.join(PKG, "config", "billee_arm.srdf")).getroot()


def test_srdf_names_exist_in_model(urdf, srdf):
    robot = ET.fromstring(urdf)
    links = {link.get("name") for link in robot.findall("link")}
    chain = srdf.find("group/chain")
    assert chain.get("base_link") in links and chain.get("tip_link") in links
    for d in srdf.findall("disable_collisions"):
        assert d.get("link1") in links and d.get("link2") in links, d.attrib
    assert "rover_body" in links


def test_group_states_within_joint_limits(urdf, srdf):
    joints = {j.get("name"): j for j in ET.fromstring(urdf).findall("joint")}
    names = {f"joint_arm_{i}" for i in range(1, 6)}
    for state in srdf.findall("group_state"):
        values = {j.get("name"): float(j.get("value")) for j in state.findall("joint")}
        assert set(values) == names, state.get("name")
        for name, value in values.items():
            limit = joints[name].find("limit")
            if limit is not None:
                assert float(limit.get("lower")) <= value <= float(limit.get("upper")), \
                    (state.get("name"), name, value)


def test_every_arm_joint_has_a_controller(urdf):
    params, notes = mc.controllers(mc.load_axes(), mc.urdf_joints(urdf))
    covered = [j for c in params["moveit_simple_controller_manager"]["controller_names"]
               for j in params["moveit_simple_controller_manager"][c]["joints"]]
    assert sorted(covered) == sorted(mc.urdf_joints(urdf)), notes
    assert not notes


def test_collision_block_is_generated(srdf):
    with open(os.path.join(PKG, "config", "billee_arm.srdf")) as f:
        text = f.read()
    block = re.search(r"BEGIN GENERATED.*?END GENERATED", text, re.DOTALL).group(0)
    assert block.count("<disable_collisions") == len(srdf.findall("disable_collisions")) > 0
