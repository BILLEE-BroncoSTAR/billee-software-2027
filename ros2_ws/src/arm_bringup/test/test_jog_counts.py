"""arm_joy_teleop.py's encoder count readout matches the drivers' rad <-> counts conversion."""

import importlib.util
import math
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


def _teleop():
    spec = importlib.util.spec_from_file_location(
        "arm_joy_teleop", os.path.join(PKG, "scripts", "arm_joy_teleop.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


T = _teleop()


def test_pxx_counts_one_joint_turn():
    # pxx: counts / 65536 * 2pi / gear_ratio = rad (pxx/socketcan_motor_backend.cpp)
    axis = {"driver": "pxx", "builtin_reduction": 121.0, "external_reduction": 1.0,
            "direction": 1}
    assert T.encoder_counts(axis, 2 * math.pi) == 65536 * 121
    assert T.encoder_counts(axis, 0.5) == round(0.5 * 65536 * 121 / (2 * math.pi))


def test_pxx_zero_position_is_added_back():
    # joint 0 = drive at zero_position: the count is the drive's own, not the joint's
    axis = {"driver": "pxx", "builtin_reduction": 121.0, "direction": 1, "zero_position": -4.146}
    assert T.encoder_counts(axis, 0.0) == round(-4.146 * 65536 * 121 / (2 * math.pi))
    assert T.encoder_counts(axis, 4.146) == 0


def test_direction_flips_sign():
    axis = {"driver": "pxx", "builtin_reduction": 51.0, "direction": -1}
    assert T.encoder_counts(axis, 1.0) == -T.encoder_counts(dict(axis, direction=1), 1.0)


def test_roboclaw_uses_rounded_qppr():
    # arm.launch.py: qppr = round(encoder_cpr * reduction) * direction; 28 * 19.2 = 537.6 -> 538
    axis = {"driver": "roboclaw", "encoder_cpr": 28, "builtin_reduction": 19.2,
            "external_reduction": 1.0, "direction": 1}
    assert T.counts_per_joint_rev(axis) == 538
    assert T.encoder_counts(axis, math.pi) == 269


def test_unknown_inputs():
    assert T.encoder_counts({"driver": "roboclaw", "output": "duty"}, 1.0) is None
    assert T.encoder_counts({"driver": "pxx", "builtin_reduction": 1.0}, None) is None


def test_every_configured_motor_has_counts():
    with open(os.path.join(PKG, "config", "arm_axes.yaml")) as f:
        axes = yaml.safe_load(f)["axes"]
    for axis in axes:
        if axis.get("output", "motor") == "motor":
            assert T.counts_per_joint_rev(axis), axis["joint"]
