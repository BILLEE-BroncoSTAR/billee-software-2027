#!/usr/bin/env python3
"""Bare-minimum joystick teleop for the arm: jog ONE joint at a time.

Joint list, speeds and limits come from config/arm_axes.yaml, so re-wiring or
renaming axes is a YAML edit only. Requires arm.launch.py and a joy_node
(arm_teleop.launch.py starts both teleop and joy_node).

Controls (defaults, raw-joystick Xbox layout, same as teleop/config/joystick.yaml):
    hold LT (axis 2)        deadman: nothing moves unless it is held past halfway
    X (button 2)            select the next joint: axis 1 .. axis 5, end effector, then
                            back to axis 1 (every non-duty axis of arm_axes.yaml, in order)
    B (button 1)            select the previous joint
    left stick vertical     jog the selected joint (full stick = test_velocity)
    hold LT + Y (button 3)  energise the duty outputs (output: duty, e.g. the solenoid);
                            released, deadman released or /joy lost = off
    A (button 0)            cycle axes 4 + 5 (sync_joints) moving together: pitch (both the
                            same direction, pitch_signs: the end joint goes up / down), roll
                            (the second reversed, sync_signs: it rotates), then back to one
                            joint at a time. X or B also go back to one joint

The drive teleop uses RT as its deadman, so arm and drive never share a trigger.
Holding both is drive mode: while RT is held the arm ignores the sticks, and it stays
locked out until LT is released and pressed again.

Safety behaviour:
  - Releasing the deadman, losing /joy for joy_timeout seconds or changing the
    selected joint stops the arm.
  - Commands never leave limits.min_position / max_position from arm_axes.yaml (null =
    none here: a RoboClaw position joint is held to the unit's own MinPos/MaxPos).
  - pxx axes (arm_can_controller) and roboclaw axes with control: position
    (arm_roboclaw_controller as a trajectory controller): a reference position is
    integrated from the stick and streamed as short trajectories; it is re-synced to
    the measured position whenever a jog starts and is not allowed to run more than
    max_lag ahead of the measured position (per axis: jog_max_lag in arm_axes.yaml).
    Stopping holds the reference (a RoboClaw: its measured position).
  - roboclaw axes with control: velocity (arm_roboclaw_controller, velocity): the
    velocity is streamed while jogging and zero is sent on every stop. Note that a
    JointGroupVelocityController holds its last command, which is why the /joy
    watchdog exists.

Parameters (ros2 run ... --ros-args -p name:=value): axes_file, deadman_axis
(-1 = use deadman_button instead), deadman_threshold, deadman_button,
drive_deadman_axis (-1 = no drive lockout), solenoid_button,
next_button, prev_button, sync_button, sync_joints, pitch_signs, sync_signs, jog_axis, invert_axis, speed_scale (fraction of
test_velocity at full stick, capped at limits.max_velocity), deadzone,
joy_timeout, rate, max_lag, arm_namespace (default /arm, arm.launch.py's), status_rate.

Selected axis readout, status_rate Hz (default 5):
  - /arm/jog_status (diagnostic_msgs/DiagnosticStatus): the selected joint(s), each with its
    position in rad and degrees and in its drive's own encoder counts, and whether it is jogging
  - stdout, whenever it changes: `arm_jog {json}` with the same values, one line (the dashboard
    shows it on its Teleop · Arm line; it keeps these lines out of its output pane)
The "selected / jogging / stopped at" log lines carry the counts too, after the position in rad
(the dashboard reads those lines: keep their "pos <rad> rad" / "from <rad> rad" /
"stopped at <rad> rad" shapes). Counts are computed from the joint position the way the driver converts them
(encoder_counts()): a P17/P20 counts 65536 per motor-shaft turn (6064h), a RoboClaw qppr per
joint turn (absolute since it powered up, or since its zero was set).
"""

import json
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

LOOKAHEAD = 0.1  # s: each streamed pxx trajectory point is this far ahead
PXX_COUNTS_PER_MOTOR_REV = 65536  # 6064h (pxx/can.hpp kPositionCountsPerRev)


def counts_per_joint_rev(axis):
    """Encoder counts per joint turn, signed by direction, as the driver converts them (the
    same derivation as arm.launch.py's gear_ratio / qppr). None if the axis has no encoder."""
    reduction = float(axis.get("builtin_reduction", 1.0)) * float(axis.get("external_reduction", 1.0))
    direction = -1 if int(axis.get("direction", 1)) < 0 else 1
    if axis.get("driver") == "pxx":
        return PXX_COUNTS_PER_MOTOR_REV * reduction * direction
    if axis.get("driver") == "roboclaw" and axis.get("encoder_cpr") is not None:
        return int(round(float(axis["encoder_cpr"]) * reduction)) * direction
    return None


def encoder_counts(axis, rad):
    """The drive's encoder count at joint position `rad` (None if unknown). A P17/P20's joint is
    its drive position minus zero_position (pxx), so that is added back: the count is the
    drive's own 6064h. (On can_interface:=mock, pxx ignores zero_position: the mock's counts
    are then off by it.)"""
    per_rev = counts_per_joint_rev(axis)
    if per_rev is None or rad is None:
        return None
    if axis.get("driver") == "pxx":
        rad = rad + float(axis.get("zero_position") or 0.0)
    return int(round(rad * per_rev / (2.0 * math.pi)))


class ArmJoyTeleop(Node):
    def __init__(self):
        super().__init__("arm_joy_teleop")
        default_axes = os.path.join(
            get_package_share_directory("arm_bringup"), "config", "arm_axes.yaml")
        p = self.declare_parameter
        axes_file = p("axes_file", default_axes).value
        # LT on the raw Xbox layout: +1 released, -1 fully pressed (0 from joy_node until
        # first touched, which counts as released).
        self.deadman_axis = p("deadman_axis", 2).value
        self.deadman_threshold = p("deadman_threshold", -0.5).value
        self.deadman = p("deadman_button", 4).value
        # The drive teleop's deadman (RT). While it is held the arm ignores the sticks.
        self.drive_deadman_axis = p("drive_deadman_axis", 5).value
        self.drive_lock = False
        self.next_btn = p("next_button", 2).value  # X (-1 = none)
        self.prev_btn = p("prev_button", 1).value  # B (-1 = none)
        # A: axes 4 + 5 together, one reversed (a differential wrist: the end joint pitches).
        self.sync_btn = p("sync_button", 0).value  # A (-1 = none)
        self.sync_joints = list(p("sync_joints", ["joint_arm_4", "joint_arm_5"]).value)
        # The two sync modes A cycles through: pitch (same direction), roll (one reversed).
        self.sync_modes = {
            "pitch": [float(x) for x in p("pitch_signs", [1.0, 1.0]).value],
            "roll": [float(x) for x in p("sync_signs", [1.0, -1.0]).value]}
        self.sync = None  # None (one joint at a time), "pitch" or "roll"
        self.jog_axis = p("jog_axis", 1).value
        self.invert = p("invert_axis", False).value
        self.speed_scale = p("speed_scale", 1.0).value
        self.deadzone = p("deadzone", 0.1).value
        self.joy_timeout = p("joy_timeout", 0.3).value
        self.max_lag = p("max_lag", 0.1).value
        rate = p("rate", 50.0).value

        with open(axes_file) as f:
            all_axes = yaml.safe_load(f)["axes"]
        # Duty outputs (output: duty, e.g. the solenoid) aren't jogged: they're held on by a button.
        self.duty_axes = [a for a in all_axes if a.get("output", "motor") == "duty"]
        self.axes = [a for a in all_axes if a.get("output", "motor") != "duty"]
        if not self.axes:
            raise RuntimeError(f"{axes_file}: no axes")
        # arm.launch.py fills arm_roboclaw_controller's joints in file order (motors only). Only
        # velocity-mode RoboClaw joints take the velocity array; position ones take trajectories.
        self.rc_joints = [a["joint"] for a in self.axes
                          if a["driver"] == "roboclaw" and not self._positional(a)]
        # Held with the deadman (LT) to energise the duty outputs; released = off.
        self.solenoid_btn = p("solenoid_button", 3).value  # Y
        self.solenoid_on = False

        self.selected = 0
        self.positions = {}
        self.joy = None
        self.joy_time = None
        self.prev_buttons = []
        self.active = False      # was jogging on the previous tick
        self.refs = {}           # joint -> position reference while jogging (positional axes)
        self.dt = 1.0 / rate

        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        ns = p("arm_namespace", "/arm").value.rstrip("/")  # arm.launch.py's namespace
        self.create_subscription(JointState, f"{ns}/joint_states", self._on_state, 10)
        self.traj_pubs = {
            driver: self.create_publisher(
                JointTrajectory, f"{ns}/{controller}/joint_trajectory", 10)
            for driver, controller in (("pxx", "arm_can_controller"),
                                       ("roboclaw", "arm_roboclaw_controller"))}
        self.vel_pub = self.create_publisher(
            Float64MultiArray, f"{ns}/arm_roboclaw_controller/commands", 10)
        self.duty_pub = self.create_publisher(
            Float64MultiArray, f"{ns}/arm_solenoid_controller/commands", 10)
        self.last_state = None
        self.status_pub = self.create_publisher(DiagnosticStatus, f"{ns}/jog_status", 10)
        self.create_timer(self.dt, self._tick)
        self.create_timer(1.0 / max(0.1, float(p("status_rate", 5.0).value)), self._status)
        # deadzone / speed_scale can be changed while running (ros2 param set /arm_joy_teleop ...).
        self.add_on_set_parameters_callback(self._on_params)

        for a in self.axes:
            if not a.get("verified", False):
                self.get_logger().warn(f"axis '{a['joint']}' is not verified in arm_axes.yaml")
        hold = (f"axis {self.deadman_axis} (LT)" if self.deadman_axis >= 0
                else f"button {self.deadman}")
        self.get_logger().info(
            f"hold {hold} to jog; buttons {self.next_btn}/{self.prev_btn} "
            f"select joint; axis {self.jog_axis} moves it. Joints: "
            f"{[a['joint'] for a in self.axes]}")
        self._announce()

    def _on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == "deadzone":
                if not 0.0 <= float(prm.value) < 1.0:
                    return SetParametersResult(successful=False, reason="deadzone must be 0-1")
                self.deadzone = float(prm.value)
                self.get_logger().info(f"deadzone {self.deadzone:.2f}")
            elif prm.name == "speed_scale":
                self.speed_scale = float(prm.value)
                self.get_logger().info(f"speed_scale {self.speed_scale:.2f}")
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ input
    def _on_state(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def _on_joy(self, msg):
        def pressed(i):  # rising edge only
            return (0 <= i < len(msg.buttons) and msg.buttons[i]
                    and not (i < len(self.prev_buttons) and self.prev_buttons[i]))

        if pressed(self.sync_btn):
            self._toggle_sync()
        step = int(pressed(self.next_btn)) - int(pressed(self.prev_btn))
        if step:
            self._stop()
            if self.sync:  # X / B leave sync mode, then step from the selected joint
                self.sync = None
                self.get_logger().info("sync off")
            # Skip joints that aren't running (e.g. the RoboClaw half launched with
            # roboclaw_port:=none), once /joint_states has shown which ones are.
            for _ in range(len(self.axes)):
                self.selected = (self.selected + step) % len(self.axes)
                if not self.positions or self.axes[self.selected]["joint"] in self.positions:
                    break
            self._announce()
        self.prev_buttons = list(msg.buttons)
        self.joy = msg
        self.joy_time = self.get_clock().now()

    def _sync_problem(self):
        """Why sync can't run with this config / these joints, or None."""
        by = {a["joint"]: a for a in self.axes}
        if len(self.sync_joints) < 2 or any(
                len(sg) != len(self.sync_joints) for sg in self.sync_modes.values()):
            return "sync_joints needs 2+ joints and one pitch_signs / sync_signs entry each"
        missing = [j for j in self.sync_joints if j not in by]
        if missing:
            return f"sync joints not in arm_axes.yaml: {missing}"
        group = [by[j] for j in self.sync_joints]
        if not all(self._positional(a) for a in group) or len({a["driver"] for a in group}) > 1:
            return "sync needs position-controlled joints on one driver"
        if self.positions and not all(j in self.positions for j in self.sync_joints):
            return f"not running: {[j for j in self.sync_joints if j not in self.positions]}"
        return None

    def _toggle_sync(self):
        """A: one joint -> pitch -> roll -> one joint."""
        self._stop()
        if self.sync is None:
            why = self._sync_problem()
            if why:
                self.get_logger().warn(f"sync not available: {why}")
                return
        order = [None, "pitch", "roll"]
        self.sync = order[(order.index(self.sync) + 1) % len(order)]
        if self.sync:
            signs = self.sync_modes[self.sync]
            rev = [j for j, sg in zip(self.sync_joints, signs) if sg < 0]
            how = ("same direction: the end joint goes up / down" if not rev else
                   f"{', '.join(rev)} reversed: the end joint rotates")
            self.get_logger().info(
                f"sync ON {self.sync}: {' + '.join(self.sync_joints)} move together, {how}; "
                f"A: {'roll' if self.sync == 'pitch' else 'back to one joint'}")
        else:
            self.get_logger().info("sync off")
        self._announce()

    def _group(self):
        """[(axis, sign)] that the stick moves now: the selected joint, or the sync joints."""
        if self.sync:
            by = {a["joint"]: a for a in self.axes}
            return [(by[j], sg) for j, sg in zip(self.sync_joints, self.sync_modes[self.sync])]
        return [(self.axes[self.selected], 1.0)]

    def _pos_text(self, group):
        vals = [self.positions.get(a["joint"]) for a, _ in group]
        return "/".join(f"{v:+.3f}" if v is not None else "?" for v in vals)

    def _counts_text(self, group):
        vals = [encoder_counts(a, self.positions.get(a["joint"])) for a, _ in group]
        return "/".join(f"{v:+d}" if v is not None else "?" for v in vals)

    def _readout(self, group):
        """'joint_arm_2 +0.512 rad (+29.3 deg) +4213760 counts', per joint, '; '-joined."""
        parts = []
        for a, _ in group:
            pos = self.positions.get(a["joint"])
            if pos is None:
                parts.append(f"{a['joint']} ? (no joint_states)")
                continue
            counts = encoder_counts(a, pos)
            parts.append(f"{a['joint']} {pos:+.3f} rad ({math.degrees(pos):+.1f} deg)"
                         + (f" {counts:+d} counts" if counts is not None else ""))
        return "; ".join(parts)

    def _status(self):
        """Publish the selected joint(s) with their encoder counts; log it while jogging."""
        group = self._group()
        values = [KeyValue(key="jogging", value=str(self.active).lower()),
                  KeyValue(key="mode", value=self.sync or "single")]
        for a, _ in group:
            pos = self.positions.get(a["joint"])
            counts = encoder_counts(a, pos)
            j = a["joint"]
            values += [
                KeyValue(key=f"{j}.driver", value=a["driver"]),
                KeyValue(key=f"{j}.rad", value="" if pos is None else f"{pos:.4f}"),
                KeyValue(key=f"{j}.deg", value="" if pos is None else f"{math.degrees(pos):.2f}"),
                KeyValue(key=f"{j}.counts", value="" if counts is None else str(counts))]
        missing = any(self.positions.get(a["joint"]) is None for a, _ in group)
        self.status_pub.publish(DiagnosticStatus(
            level=DiagnosticStatus.WARN if missing else DiagnosticStatus.OK,
            name="+".join(a["joint"] for a, _ in group),
            message=("jogging " if self.active else "selected ") + self._readout(group),
            hardware_id="arm", values=values))
        state = {"jogging": self.active, "mode": self.sync or "single", "joints": [
            {"joint": a["joint"], "driver": a["driver"],
             "rad": None if self.positions.get(a["joint"]) is None
             else round(self.positions[a["joint"]], 4),
             "deg": None if self.positions.get(a["joint"]) is None
             else round(math.degrees(self.positions[a["joint"]]), 2),
             "counts": encoder_counts(a, self.positions.get(a["joint"]))}
            for a, _ in group]}
        if state != self.last_state:  # only on change: no line a tick while the arm holds
            self.last_state = state
            print("arm_jog " + json.dumps(state, separators=(",", ":")), flush=True)

    def _announce(self):
        if self.sync:
            group = self._group()
            self.get_logger().info(
                f"selected [S/{len(self.axes)}] {'+'.join(a['joint'] for a, _ in group)} ({self.sync}) "
                f"pos {self._pos_text(group)} rad ({self._counts_text(group)} counts), synced: "
                f"{', '.join(a['joint'] + ' x' + format(sg, '+g') for a, sg in group)}")
            return
        a = self.axes[self.selected]
        lim = a["limits"]
        limits = (f"limits [{lim['min_position']}, {lim['max_position']}]"
                  if lim.get("min_position") is not None or lim.get("max_position") is not None
                  else "limits: the RoboClaw's MinPos/MaxPos")
        self.get_logger().info(
            f"selected [{self.selected + 1}/{len(self.axes)}] {a['joint']} ({a['driver']}) "
            f"pos {self._pos_text([(a, 1.0)])} rad ({self._counts_text([(a, 1.0)])} counts), "
            f"{limits}")

    def _command(self):
        """Stick value in [-1, 1] if jogging is allowed right now, else None."""
        if self.joy is None or self.joy_time is None:
            return None
        age = (self.get_clock().now() - self.joy_time).nanoseconds * 1e-9
        if age > self.joy_timeout:
            return None
        b, ax = self.joy.buttons, self.joy.axes
        if self.deadman_axis >= 0:
            held = (0 <= self.deadman_axis < len(ax)
                    and ax[self.deadman_axis] < self.deadman_threshold)
        else:
            held = 0 <= self.deadman < len(b) and bool(b[self.deadman])
        driving = (0 <= self.drive_deadman_axis < len(ax)
                   and ax[self.drive_deadman_axis] < self.deadman_threshold)
        if driving and held and not self.drive_lock:
            self.get_logger().info("drive deadman held: arm locked out until LT is released")
        # Both deadmen held = drive mode: the drive teleop uses the same left stick. The lockout
        # lasts until the arm deadman is released, so letting go of RT with the stick still
        # pushed doesn't start an arm jog.
        if driving:
            self.drive_lock = True
        if not held:
            self.drive_lock = False
            return None
        if self.drive_lock:
            return None
        if not 0 <= self.jog_axis < len(ax):
            return None
        value = -ax[self.jog_axis] if self.invert else ax[self.jog_axis]
        return 0.0 if abs(value) < self.deadzone else max(-1.0, min(1.0, value))

    # ----------------------------------------------------------------- output
    @staticmethod
    def _limits(a):
        """(lo, hi) in rad from arm_axes.yaml; null = unbounded here."""
        lim = a["limits"]
        lo, hi = lim.get("min_position"), lim.get("max_position")
        return (float("-inf") if lo is None else lo, float("inf") if hi is None else hi)

    @staticmethod
    def _positional(a):
        """Jogged by streaming position targets: P17/P20, or a RoboClaw with control: position."""
        return a["driver"] == "pxx" or a.get("control", "velocity") == "position"

    def _send_position(self, a, position):
        point = JointTrajectoryPoint(positions=[position])
        # P17/P20 (CSP): the trajectory controller eases the drive there over LOOKAHEAD. A
        # RoboClaw runs its own speed/accel profile to each target (limits.max_velocity /
        # max_acceleration), so its target goes through within one tick: eased, the target it
        # got was only ~10 % of the way ahead and the motor crawled.
        ahead = self.dt if a["driver"] == "roboclaw" else LOOKAHEAD
        point.time_from_start = DurationMsg(sec=0, nanosec=int(ahead * 1e9))
        self.traj_pubs[a["driver"]].publish(
            JointTrajectory(joint_names=[a["joint"]], points=[point]))

    def _send_positions(self, axes, positions):
        """One trajectory for several joints of one driver (sync mode)."""
        point = JointTrajectoryPoint(positions=list(positions))
        ahead = self.dt if axes[0]["driver"] == "roboclaw" else LOOKAHEAD
        point.time_from_start = DurationMsg(sec=0, nanosec=int(ahead * 1e9))
        self.traj_pubs[axes[0]["driver"]].publish(
            JointTrajectory(joint_names=[a["joint"] for a in axes], points=[point]))

    def _send_rc(self, joint, velocity):
        # One entry per RoboClaw motor the controller actually has: arm.launch.py leaves out the
        # joints of a unit that didn't answer, and the controller rejects a command of the wrong
        # size ("command size (3) does not match number of interfaces (1)"). Its joints are the
        # configured ones that appear in /arm/joint_states, in file order.
        present = [j for j in self.rc_joints if j in self.positions] or self.rc_joints
        cmd = [0.0] * len(present)
        if joint is not None and joint in present:
            cmd[present.index(joint)] = velocity
        self.vel_pub.publish(Float64MultiArray(data=cmd))

    def _stop(self):
        if not self.active:
            return
        group = self._group()
        holds = []
        for a, _ in group:
            if not self._positional(a):
                for _ in range(3):  # make sure the zero gets through
                    self._send_rc(None, 0.0)
                continue
            pos = self.positions.get(a["joint"])
            if a["driver"] == "roboclaw" and pos is not None:
                # Its reference may be ahead (jog_max_lag): hold where it really is, or it
                # would keep going after LT is released. The RoboClaw decelerates to it.
                holds.append((a, pos))
            elif a["joint"] in self.refs:
                holds.append((a, self.refs[a["joint"]]))  # hold where we are
        if len(holds) == 1:
            self._send_position(*holds[0])
        elif holds:
            self._send_positions([a for a, _ in holds], [v for _, v in holds])
        self.active = False
        self.refs = {}
        self.get_logger().info(f"{'+'.join(a['joint'] for a, _ in group)} stopped at "
                               f"{self._pos_text(group)} rad ({self._counts_text(group)} counts)")

    def _send_duty(self, on):
        if self.duty_axes:
            self.duty_pub.publish(Float64MultiArray(
                data=[float(a.get("duty", 1.0)) if on else 0.0 for a in self.duty_axes]))

    def _solenoid(self, allowed):
        """Duty outputs on only while the deadman (allowed) and the solenoid button are held."""
        b = self.joy.buttons if self.joy is not None else []
        on = bool(allowed and 0 <= self.solenoid_btn < len(b) and b[self.solenoid_btn])
        if on != self.solenoid_on:
            self.get_logger().info(f"solenoid {'ON' if on else 'off'}")
        self.solenoid_on = on
        self._send_duty(on)  # every tick: the controller holds the last command

    def _tick(self):
        stick = self._command()
        self._solenoid(stick is not None)
        group = self._group()
        names = "+".join(a["joint"] for a, _ in group)
        poss = [self.positions.get(a["joint"]) for a, _ in group]
        if stick is None or any(p is None for p in poss):
            if stick is not None:
                self.get_logger().warn(f"no arm joint_states for {names}",
                                       throttle_duration_sec=2.0)
            self._stop()
            return

        # Full stick: the slowest joint's speed, so synced joints move by the same amount.
        speed = min(min(a["test_velocity"] * self.speed_scale, a["limits"]["max_velocity"])
                    for a, _ in group)
        velocity = stick * speed

        if not self.active:
            if velocity == 0.0:
                return
            self.active = True
            self.refs = {a["joint"]: p for (a, _), p in zip(group, poss)}
            self.get_logger().info(f"jogging {names} from {self._pos_text(group)} rad "
                                   f"({self._counts_text(group)} counts)")

        targets = []
        for (a, sign), pos in zip(group, poss):
            joint = a["joint"]
            v = velocity * sign
            lo, hi = self._limits(a)
            # A joint that starts outside its limits may only move back toward them. Clamping
            # its target into [lo, hi] would make a position drive (CSP) jump there at full speed.
            lo, hi = min(lo, pos), max(hi, pos)
            if not self._positional(a):  # velocity-mode RoboClaw (never in sync mode)
                if (v > 0 and pos >= hi) or (v < 0 and pos <= lo):
                    self.get_logger().warn(f"{joint} at limit ({pos:+.3f} rad)",
                                           throttle_duration_sec=1.0)
                    v = 0.0
                self._send_rc(joint, v)
                return
            ref = self.refs.get(joint, pos) + v * self.dt
            # Don't let the reference run away from a drive that is lagging or stuck.
            lag = float(a.get("jog_max_lag") or self.max_lag)
            ref = max(pos - lag, min(pos + lag, ref))
            self.refs[joint] = max(lo, min(hi, ref))
            target = max(lo, min(hi, self.refs[joint] + v * LOOKAHEAD))
            if (v > 0 and target >= hi) or (v < 0 and target <= lo):
                self.get_logger().warn(f"{joint} at limit ({pos:+.3f} rad, limits "
                                       f"[{lo:+.3f}, {hi:+.3f}])", throttle_duration_sec=1.0)
            targets.append(target)
        if len(group) == 1:
            self._send_position(group[0][0], targets[0])
        else:
            self._send_positions([a for a, _ in group], targets)


def main():
    rclpy.init()
    node = ArmJoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._stop()
            node._send_duty(False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
