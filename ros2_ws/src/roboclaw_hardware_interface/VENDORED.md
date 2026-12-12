# Vendored: roboclaw_hardware_interface

| | |
|---|---|
| upstream | https://github.com/dumbotics/roboclaw_hardware_interface |
| commit | `ae009807f750ef607a1fd3acdfbb3c047c168e11` |
| license | Apache-2.0 (see `LICENSE`), Copyright Eric Cox 2023 |
| vendored | 2026-11-11, replacing the git submodule. Upstream's `.github/` CI was dropped. |

This is a normal directory in our repo now: edit and commit it like any other package.
Local changes are marked `BILLEE:` in the source.

## Local changes

- **`baud_rate` hardware param** (optional, default 38400) passed to
  `roboclaw_serial::SerialDevice`. `arm_bringup/arm.launch.py` sets it from its
  `roboclaw_baud` arg (default 115200).
- **Fail on init if the port can't be opened.** Upstream carried on with a closed port and
  failed on first use.
- **Serial errors no longer crash `ros2_control_node`.** `read()`/`write()` catch
  per-unit exceptions, log a warning and skip that cycle. Only 5 failures in a row (50 ms at
  100 Hz) return `ERROR`, which makes controller_manager deactivate the hardware. Upstream
  let the exception escape, which killed every hardware system in the process, including
  the arm's CAN axes.
- **Base `on_init` is now called.** Upstream skipped `SystemInterface::on_init(info)`, so the
  component had an empty name (logged as hardware `''`), and
  `ros2 control set_hardware_component_state` couldn't address it.
- **Zero speed on deactivate** (`on_deactivate`). Upstream left the last speed command
  running on the RoboClaws. On a clean shutdown (Ctrl-C), controller_manager deactivates the
  hardware, so the motors now stop.
- **No driving unless ACTIVE.** Humble keeps calling `write()` on INACTIVE hardware, with
  whatever a still-active controller left in the command interfaces. `write()` now sends
  zero speed unless the hardware is ACTIVE.
- Address-range error message corrected to [128:135].
- **Per-joint Jetson GPIO limit-switch input.** `third_party/JetsonGPIO` is a pinned Git
  submodule, linked directly into this package. A RoboClaw `<joint>` may have an optional
  `limit_switch` parameter containing a non-negative Jetson **BOARD** pin number. The hardware
  plugin creates a `LimitSwitch` owned by that joint's `MotorJoint`; it is deliberately only an
  input at this layer, with no automatic change to RoboClaw commands.

- **Position control** (2026-12-11). A joint whose `<command_interface>` is `position`
  (not `velocity`) is driven with the RoboClaw's position PID: each new target goes out as
  command 65/66 (speed `max_velocity`, accel/decel `max_acceleration`, both rad-based joint
  parameters, required), "run now", only when the target in counts changes. Its position state
  is **absolute** (encoder count / counts-per-rad), not relative to activation, so it matches
  the RoboClaw's targets and MinPos/MaxPos and survives a restart of ROS. Before the first
  read there is no target, so nothing is sent. Not ACTIVE: nothing is sent to position
  channels (they keep holding). Deactivate: they hold where they are.
- **Settings check on activation** (`on_activate`). Each unit is read; a channel is
  **disabled** (logged as ERROR, never commanded) if its QPPS is 0, it's a position channel
  with position P 0 or outside its MinPos/MaxPos, or a velocity channel with velocity P, I, D
  all 0; a unit that doesn't answer has all its channels disabled. Activation still
  succeeds: Humble's `ros2_control_node` aborts if a component fails to activate at startup,
  which would take the arm's CAN axes down too. Position targets are clamped into
  MinPos/MaxPos. (Found on the rover: untuned velocity PIDs acknowledged every speed command
  and never moved, with no error anywhere.)

### Jetson GPIO deployment

Configure actual pins only after verifying their wiring and polarity. `limit_switch` uses
JetsonGPIO's `BOARD` numbering, and is configured per RoboClaw joint by the ros2_control
hardware description. For example, the generated joint parameter from `arm_axes.yaml` can be
`limit_switch: 1`. The `MotorJoint` owns the resulting `LimitSwitch`; future control code can
call `is_pressed()` to choose how that axis should respond. The policy for stopping or reversing
an axis remains deliberately outside the generic hardware plugin.

The regular colcon install deliberately does **not** write system udev files. It installs the
upstream `99-gpio.rules` beside this package at
`share/JetsonGPIO/udev/99-gpio.rules`; deploy that rule through the Jetson's system
configuration, then reload udev rules, so the ROS user can access GPIO without running the
controller as root. GPIO control is supplementary: any e-stop or critical motor-enable circuit
must still be electrically fail-safe.

None of this helps if `ros2_control_node` is killed (`kill -9`, a crash, a Jetson power
loss): the RoboClaws keep the last speed. **Set each RoboClaw's serial timeout** (Motion
Studio, or packet command 14) so they stop on their own.

### How these were tested

- `roboclaw_serial` unit tests: 8 passing (2 upstream, 6 new).
- End to end: the real plugin, via `arm_bringup/arm.launch.py`, against a fake RoboClaw on a
  pseudo-terminal that sends replies one byte at a time.
  - A 0.1 rad jog moved exactly the expected 76 counts.
  - Dropping every 50th reply only produced warnings.
  - Ctrl-C and a lifecycle deactivate both stopped a running motor.
- Position control and the settings check, 2026-12-11: the real plugin via `arm.launch.py`
  (mock CAN half) against a fake RoboClaw pair on a pseudo-terminal that simulates the
  encoders. Activation sent hold targets equal to the current counts (no jump). A 1 s
  full-stick jog at 0.3 rad/s moved 0.30 rad. A 0.1 rad `arm_slow_jog.py` moved 8.6 counts
  (538 counts/turn). A unit reading position P 0, or a channel outside MinPos/MaxPos, was
  disabled and never sent a command, and the rest of the arm kept running.
- **Not yet tested on real RoboClaw hardware.**

Still as upstream: velocity command interface and position state only, with position
**relative to activation** (0 rad at startup). There's no mock mode;
`arm_bringup/arm.launch.py roboclaw_port:=mock` substitutes `mock_components/GenericSystem`.
