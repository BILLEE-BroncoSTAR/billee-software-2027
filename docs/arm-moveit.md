# Arm motion planning: MoveIt 2 (`arm_moveit_config`)

Code: [`ros2_ws/src/arm_moveit_config/`](../ros2_ws/src/arm_moveit_config).

MoveIt plans collision-free moves for the arm and runs them through the same controllers as the
joystick teleop (`arm_bringup`). It runs in the `/arm` namespace next to the arm driver.

```
arm.launch.py (arm_bringup)            arm_description.launch.py        move_group.launch.py
  ros2_control_node /arm                 robot_state_publisher /arm       joint_state_filter /arm
   ├ arm_can_controller (JTC)  <─┐        /arm/joint_states -> TF          /arm/joint_states -> /arm/joint_states/moveit
   │   joint_arm_1..3 (P17/P20)  │                                         move_group /arm
   └ arm_roboclaw_controller ◄───┼──── FollowJointTrajectory ───────────── (OMPL, KDL IK)
       joint_arm_4..5 (RoboClaw) │                                         rviz2 (MotionPlanning, rviz:=true)
   /arm/joint_states ────────────┘
```

## Run

All commands from `ros2_ws/`, with `pixi run` (or in a `pixi shell`); add `-e l4t` on the Jetson.

```bash
# Everything on a mock arm (no hardware). RViz needs a display: the ground station.
ros2 launch arm_moveit_config demo.launch.py
ros2 launch arm_moveit_config demo.launch.py rviz:=false      # headless

# With the real arm (or a mock one) already running:
ros2 launch arm_bringup arm.launch.py                          # mock: can_interface:=mock roboclaw_port:=mock
ros2 launch arm_description arm_description.launch.py          # or rover.launch.py, which includes it
ros2 launch arm_moveit_config move_group.launch.py             # rviz:=true for the planning GUI
```

In RViz (MotionPlanning panel): drag the marker at the grabber's tip, or pick `ready` / `home` as
Goal State, then **Plan** and **Execute**. The velocity and acceleration scaling sliders start at
10 % (`config/joint_limits.yaml`).

From code, use the `/arm/move_action` action (`moveit_msgs/action/MoveGroup`, group `arm`). The
other `move_group` services are in `/arm` too: `compute_ik`, `compute_fk`, `check_state_validity`,
`plan_kinematic_path`, `get_planning_scene`, and the `execute_trajectory` action.

> **Before executing on the real arm:** every axis in `arm_axes.yaml` is still `verified: false`.
> MoveIt trusts the joint directions, the zero positions and the gearing completely: a wrong
> `direction` means a plan that clears the rover in RViz drives the real arm into it. The RoboClaw
> axes 4 and 5 read 0 rad wherever they powered up, so home them before planning. Check each axis
> with `arm_slow_jog.py` first ([ARM_BRINGUP_GUIDE.md](ARM_BRINGUP_GUIDE.md)), and keep a hand on
> the e-stop for the first plans.

## What it plans with

| | From |
|---|---|
| Arm links, joints, joint position limits | `arm_description`'s `arm_standalone.urdf.xacro` (the imported Fusion model), with the same `mount_*` / `camera_*` / `tcp_xyz` defaults as `arm_description.launch.py`. Pass the same overrides to both launches |
| Rover body (collision only) | `robot_description`'s rover URDF: every link below `base_link` (chassis, suspension, wheels at 0 rad, ZED) as one link, `rover_body`, built at launch (`launch/moveit_common.py`) |
| Controllers | `arm_bringup/config/arm_axes.yaml`: `driver: pxx` → `arm_can_controller`, RoboClaw `control: position` → `arm_roboclaw_controller`. Joints not in the URDF (`end_effector`, `solenoid`) are left out |
| Joint speed / acceleration | `arm_axes.yaml`'s `limits.max_velocity` / `limits.max_acceleration`, else `config/joint_limits.yaml` (the P17/P20 accelerations there are placeholders) |
| Planning group, named poses, collision matrix | `config/billee_arm.srdf` |
| IK | `config/kinematics.yaml`: KDL, **position only** |
| Planner | OMPL (RRTConnect), `moveit_configs_utils` defaults |

**Planning group `arm`:** the chain `arm_base_link` → `arm_tcp_link`, `joint_arm_1` … `joint_arm_5`.
`arm_tcp_link` is the far end of the grabber block, 0.153 m from the roll joint along the grabber
(`tcp_xyz`, in `arm_description`'s `arm.urdf.xacro`).

**Five joints, position-only IK:** five joints can't place the grabber at every position *and*
orientation, so a pose goal is solved for the TCP's position only, and the grabber ends up at
whatever angle the arm can give there. For a set approach angle (level, or square to a key), plan
to a joint goal, or add orientation constraints to the request. KDL is the only IK plugin in this
RoboStack build (`pick_ik` and TRAC-IK aren't packaged for ROS build 18).

**Named poses** (SRDF): `home` is every joint at 0: the arm's zero pose, folded in above its base
(measured 2026-12-17, turntable turned 0.2 rad to clear the antenna: `arm_axes.yaml`'s `zero_position`, with the URDF re-zeroed to match,
[arm-camera.md](arm-camera.md#importing-the-new-arm-kevin) `--zero`). `straight_out` is the pose the
Fusion model was exported in (arm straight out forward; singular, a poor place to start planning
from). `ready` is upper arm up, forearm and grabber angled down and forward, clear of the rover.

> **The zero pose clears the antenna.** The pose measured as the arm's zero (2026-12-17) had the
> elbow and wrist inside the antenna's collision box. The zero is the nearest turntable angle that
> clears it, +0.200 rad (11.5°) from the measured one (joint 1's `zero_position` −2.648 instead of
> −2.848). So the collision matrix keeps the antenna checked against the forearm: a matrix made at
> a `home` in contact would disable those pairs ("Default") for every pose.

**`joint_state_filter.py`** passes `move_group` only the URDF's joints. The driver also publishes
`end_effector`, and MoveIt 2.5 logs an error for each unknown joint in every message (100 a second).
It does not fill in missing joints: with the RoboClaws not reporting, MoveIt sees joints 4-5 missing
and won't plan, instead of planning from a made-up 0 rad.

## After a new arm (or rover) URDF

1. Import the arm with `arm_description`'s `import_urdf.py`
   ([arm-camera.md](arm-camera.md#importing-the-new-arm-kevin)). Set both limits on every Fusion
   joint first: they're MoveIt's joint limits.
2. Check the SRDF still matches: `arm_base_link` / `arm_tcp_link` exist, and `ready` is within the
   new limits and collision-free (the tests below check both names and limits).
3. Regenerate the collision matrix: with the demo running,
   ```bash
   ros2 launch arm_moveit_config demo.launch.py rviz:=false &
   ros2 run arm_moveit_config generate_collision_matrix.py --write src/arm_moveit_config/config/billee_arm.srdf
   ```
   It samples 10 000 random poses through `/arm/check_state_validity` and disables checking for the
   link pairs that are adjacent, touch at `home`, touch in ≥ 95 % of poses, or never touch, as the
   MoveIt setup assistant does. It prints the pairs it keeps checking. Restart `move_group` to use it.
4. Run the tests:
   ```bash
   PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pixi run python -m pytest -q src/arm_moveit_config/test src/arm_description/test
   ```

## Files

| File | |
|---|---|
| `launch/move_group.launch.py` | `move_group` + `joint_state_filter.py` in `/arm`; `rviz:=true` adds RViz. Args: `mount_xyz`, `mount_rpy`, `camera_xyz`, `camera_rpy`, `tcp_xyz`, `parent`, `with_camera` (empty = the xacro's default), `axes_file`, `use_sim_time` |
| `launch/demo.launch.py` | mock arm (`arm.launch.py can_interface:=mock roboclaw_port:=mock`) + arm TF + `move_group.launch.py`; `rviz` (default `true`) |
| `launch/moveit_common.py` | builds the parameters: the model with `rover_body`, controllers and limits from `arm_axes.yaml`. Not a launch file |
| `config/billee_arm.srdf` | group `arm`, `home` / `straight_out` / `ready`, the generated `<disable_collisions>` block |
| `config/kinematics.yaml` | KDL, `position_only_ik: true` |
| `config/joint_limits.yaml` | fallback speed / acceleration limits; default scaling 0.1 |
| `config/trajectory_execution.yaml` | execution monitoring and start tolerance (0.01 rad) |
| `rviz/moveit.rviz` | MotionPlanning display, Move Group Namespace `/arm`, fixed frame `base_link` |
| `scripts/generate_collision_matrix.py` | regenerates the SRDF's collision matrix from a running `move_group` |
| `scripts/joint_state_filter.py` | `/arm/joint_states` → `/arm/joint_states/moveit`, URDF joints only |

## Known, harmless

- `move_group`: `No 3D sensor plugin(s) defined for octomap updates`. No depth camera feeds the
  planning scene yet: obstacles are only the rover body (and anything added to the scene).
- Mock arm: `arm_solenoid_controller` fails to activate (see the repo's `CLAUDE.md`); MoveIt doesn't
  use it.
- `Execution of motions should always start at the robot's current state`: a request that sets a
  start state gets it replaced by the current one when executed.

## Status

Tested on the mock arm (`demo.launch.py`, x86 `default` environment, 2026-12-17): a joint goal and
a position goal planned and executed on both controllers together (final error < 0.001 rad, TCP
within 7 mm of a 10 mm-tolerance target), a goal inside the chassis refused, the collision matrix
generated. Not yet run: RViz's MotionPlanning panel (no display on the test machine), the Jetson
(`l4t`) build, and the real arm.

Placeholders that affect every plan: the arm's mount on the rover (`mount_xyz` `0.352 0 0.319`,
estimated from the first CAD export), the TCP and camera positions on the grabber, the P17/P20
accelerations, and every `arm_axes.yaml` direction and zero.
