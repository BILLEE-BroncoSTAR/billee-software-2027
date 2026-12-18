"""joint_state_restamp fills in the joints the driver leaves out (RoboClaw wrist unplugged)."""

from arm_description.joint_state_restamp import fill_missing, held_state, movable_joints
from sensor_msgs.msg import JointState

URDF = """<robot name="t">
  <link name="a"/><link name="b"/><link name="c"/><link name="d"/><link name="e"/>
  <joint name="j1" type="continuous"><parent link="a"/><child link="b"/></joint>
  <joint name="j2" type="revolute"><parent link="b"/><child link="c"/></joint>
  <joint name="fixed" type="fixed"><parent link="c"/><child link="d"/></joint>
  <joint name="m" type="revolute"><parent link="c"/><child link="e"/><mimic joint="j2"/></joint>
</robot>"""


def test_movable_joints_skip_fixed_and_mimic():
    assert movable_joints(URDF) == ["j1", "j2"]


def test_fill_missing_adds_zeros_and_keeps_the_rest():
    msg = JointState(name=["j2"], position=[1.5], velocity=[0.1], effort=[])
    assert fill_missing(msg, ["j1", "j2"]) == ["j1"]
    assert msg.name == ["j2", "j1"]
    assert list(msg.position) == [1.5, 0.0]
    assert list(msg.velocity) == [0.1, 0.0]
    assert list(msg.effort) == []  # not carried per joint: left empty


def test_fill_missing_nothing_missing():
    msg = JointState(name=["j1", "j2"], position=[0.2, 0.3])
    assert fill_missing(msg, ["j1", "j2"]) == []
    assert msg.name == ["j1", "j2"]


def test_held_state_uses_last_known_else_zero():
    msg = held_state(["joint_arm_1", "joint_arm_2", "joint_arm_3"], {"joint_arm_2": 1.5})
    assert list(msg.name) == ["joint_arm_1", "joint_arm_2", "joint_arm_3"]
    assert list(msg.position) == [0.0, 1.5, 0.0]
