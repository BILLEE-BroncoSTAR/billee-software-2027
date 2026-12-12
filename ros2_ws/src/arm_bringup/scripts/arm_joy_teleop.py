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
next_button, prev_button, jog_axis, invert_axis, speed_scale (fraction of
test_velocity at full stick, capped at limits.max_velocity), deadzone,
joy_timeout, rate, max_lag, arm_namespace (default /arm, arm.launch.py's).
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

LOOKAHEAD = 0.1  # s: each streamed pxx trajectory point is this far ahead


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
        self.reference = None    # position reference while jogging (positional axes)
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
        self.create_timer(self.dt, self._tick)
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

        step = int(pressed(self.next_btn)) - int(pressed(self.prev_btn))
        if step:
            self._stop()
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

    def _announce(self):
        a = self.axes[self.selected]
        lim = a["limits"]
        pos = self.positions.get(a["joint"])
        pos = f"{pos:+.3f}" if pos is not None else "?"
        limits = (f"limits [{lim['min_position']}, {lim['max_position']}]"
                  if lim.get("min_position") is not None or lim.get("max_position") is not None
                  else "limits: the RoboClaw's MinPos/MaxPos")
        self.get_logger().info(
            f"selected [{self.selected + 1}/{len(self.axes)}] {a['joint']} ({a['driver']}) "
            f"pos {pos} rad, {limits}")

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
        point.time_from_start = DurationMsg(sec=0, nanosec=int(LOOKAHEAD * 1e9))
        self.traj_pubs[a["driver"]].publish(
            JointTrajectory(joint_names=[a["joint"]], points=[point]))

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
        a = self.axes[self.selected]
        if self._positional(a):
            pos = self.positions.get(a["joint"])
            if a["driver"] == "roboclaw" and pos is not None:
                # Its reference may be far ahead (jog_max_lag): hold where it really is, or it
                # would keep going after LT is released. The RoboClaw decelerates to it.
                self._send_position(a, pos)
            elif self.reference is not None:
                self._send_position(a, self.reference)  # hold where we are
        else:
            for _ in range(3):  # make sure the zero gets through
                self._send_rc(None, 0.0)
        self.active = False
        self.reference = None
        self.get_logger().info(f"{a['joint']} stopped at "
                               f"{self.positions.get(a['joint'], float('nan')):+.3f} rad")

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
        a = self.axes[self.selected]
        joint = a["joint"]
        pos = self.positions.get(joint)
        if stick is None or pos is None:
            if stick is not None and pos is None:
                self.get_logger().warn(f"no arm joint_states for {joint}",
                                       throttle_duration_sec=2.0)
            self._stop()
            return

        lim = a["limits"]
        lo, hi = self._limits(a)
        # A joint that starts outside its limits may only move back toward them. Clamping
        # its target into [lo, hi] would make a position drive (CSP) jump there at full speed.
        lo, hi = min(lo, pos), max(hi, pos)
        speed = min(a["test_velocity"] * self.speed_scale, lim["max_velocity"])
        velocity = stick * speed

        if not self.active:
            if velocity == 0.0:
                return
            self.active = True
            self.reference = pos
            self.get_logger().info(f"jogging {joint} from {pos:+.3f} rad")

        if self._positional(a):
            ref = self.reference + velocity * self.dt
            # Don't let the reference run away from a drive that is lagging or stuck.
            lag = float(a.get("jog_max_lag") or self.max_lag)
            ref = max(pos - lag, min(pos + lag, ref))
            self.reference = max(lo, min(hi, ref))
            target = max(lo, min(hi, self.reference + velocity * LOOKAHEAD))
            if (velocity > 0 and target >= hi) or (velocity < 0 and target <= lo):
                self.get_logger().warn(f"{joint} at limit ({pos:+.3f} rad, limits "
                                       f"[{lo:+.3f}, {hi:+.3f}])", throttle_duration_sec=1.0)
            self._send_position(a, target)
        else:
            if (velocity > 0 and pos >= hi) or (velocity < 0 and pos <= lo):
                self.get_logger().warn(f"{joint} at limit ({pos:+.3f} rad)",
                                       throttle_duration_sec=1.0)
                velocity = 0.0
            self._send_rc(joint, velocity)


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
