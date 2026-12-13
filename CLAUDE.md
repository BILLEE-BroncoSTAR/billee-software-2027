# CLAUDE.md — billee-software-2027

ROS 2 Humble software for the BILLEE rover (URC 2027): six-wheel diff drive on ODESC controllers
over CAN, a 6-axis arm (P17/P20 drives on CAN + RoboClaws), a RealSense D435i on the arm with
ArUco + keyboard localization, ZED 2i perception, five CSI cameras, a Gazebo sim, and a web
dashboard that runs it all. Start with `README.md` (layout, run commands) and the per-package
docs table in it (`docs/*.md`); this file is what those don't tell you.

## Machines

| Machine | What | Pixi env | Container |
|---|---|---|---|
| Rover Jetson (Orin, JetPack 6.2 / L4T r36.4) | all the hardware | `l4t` | `.devcontainer/l4t/` |
| Dev testbed Jetson (Orin Nano, 8 GB) | **only a RealSense D435i**: no CAN (`can2`/`can3`), no ODESCs, no arm, no ZED, no CSI cameras | `l4t` | `.devcontainer/l4t/` |
| Ground station (x86 + NVIDIA) | dashboard, RViz, Foxglove, F´ GDS pages | `default` | `.devcontainer/devcontainer.json` |

If you're on the testbed (`lsusb` shows only the `8086:0b3a` RealSense; `ip -br link` has no
`can2`), test with the sim drivetrain and the mock arm. What runs on the testbed also runs on the
real rover (the user has confirmed this); don't "fix" failures that only come from missing hardware.

## Running ROS from a Claude session

Claude runs on the **host**; ROS, colcon and pixi exist only inside the dev container.

```bash
docker ps --format '{{.Names}} {{.Image}}'          # name changes per rebuild (vsc-billee-software-2027-*)
docker exec <name> bash -lc 'cd /workspaces/billee-software-2027/ros2_ws && pixi run -e l4t <cmd>'
```

- Host `/tmp` is mounted at `/host/tmp` in the container: put scripts/logs in the session
  scratchpad and run them as `/host<scratchpad>/script.sh`.
- `pixi run` sources `install/local_setup.sh` and `dds_env.sh` (FastDDS on loopback + wired only,
  `ROS_DOMAIN_ID=42`). In a script, also `source install/setup.bash`.
- Anything with `mode:=sim` needs a display: prefix `xvfb-run -a vglrun -d egl` (the dashboard
  does), or Gazebo aborts with "Couldn't open X display" and takes the launch down.
- Start long launches with `setsid nohup ... &` and a log file. To stop: SIGINT the
  `.../bin/python .../bin/ros2 launch` PID only (`pkill -f "ros2 launch"` also hits the
  xvfb-run/pixi wrappers and orphans Gazebo/Xvfb), then check `ps -eo pid,etimes,args` and kill
  leftovers by PID. The container shares the host's PID namespace.
- **Never leave a test stack running** when you hand back: the user starts modes from the
  dashboard, and two stacks mean two camera drivers, two encoders, two Gazebos (load 40+,
  flickering Foxglove video). Check `ps` for a dashboard stack before launching yours.
- The F´ GDS processes (`fprime-gds`, `gds-run-loop.sh` in `screen` sessions
  `billee-lan-gds` / `billee-scm-lan-gds`) belong to the user and run for days. Leave them alone.
- sudo needs a password on the Jetsons: hand host-level commands (apt, udev, systemd) to the user.
  On JetPack 6.2.1, `apt install nvidia-container` reinstalls Docker in the background; read
  README §1 before touching Docker or the NVIDIA runtime.

## Build and test

```bash
pixi run -e l4t build                                    # whole workspace (Jetson: add --parallel-workers 2 --executor sequential)
pixi run -e l4t colcon build --symlink-install --packages-select arm_vision chassis_bringup
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pixi run -e l4t python -m pytest -q src/perception/arm_vision/test src/rcm_telemetry/test
make test-dash                                            # dashboard unit tests (host python3, no ROS needed)
```

- Plain `pytest` in the pixi env dies on the `launch_testing` plugin
  (`PluginValidationError`); `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` avoids it.
- After a build that adds a package, already-open shells need `source install/local_setup.bash`.

## The dashboard (`BILLEE-dashboard-tool/`, a submodule)

- Separate repo: github.com/LucaLanzi/BILLEE-dashboard-tool, tracked on its `main`. Keep only
  `main` there. Change it on `main` inside the submodule, push the submodule **first**, then
  commit the new pointer in this repo (`git add BILLEE-dashboard-tool`), or other clones get a
  commit they can't fetch.
- `billee_dash/modes.py` turns a mode + options into the exact commands per machine. Print a
  plan without running anything:
  `python3 -c "from billee_dash import modes; print(modes.build('teleop-arm', {'drivetrain':'sim','arm_hw':'mock'}))"`
- Commander (ground station, `billee_dash/commander.py`) ↔ agent (`billee_dash/agent.py`, uploaded
  to the rover host over SSH, runs commands via `docker exec`).
- `config/dashboard.json` holds defaults; Foxglove layoutIds (`foxglove.layouts.rover/arm`) are
  per-user and empty in the repo, so Foxglove keeps its last layout until they're set.

## Teleop · Arm (what the dashboard runs on the rover)

```
ros2 launch chassis_bringup rover.launch.py mode:=real camera:=cloud arm_tf:=arm status_light:=teleop
ros2 launch arm_bringup arm.launch.py                   # mock: can_interface:=mock roboclaw_port:=mock
ros2 launch arm_bringup arm_teleop.launch.py joy:=false
```

`rover.launch.py` includes `arm_vision/arm_camera.launch.py` (RealSense driver → `/arm_cam/*`,
H.264 `/arm_cam/color/video`, `aruco_node`, `keyboard_node`) when a RealSense is on USB, the
arm's TF (`arm_description`, `base_link → … → arm_cam_link`), `rcm_telemetry` battery gauges, and
`foxglove_bridge` on :8765. Foxglove layout: `chassis_bringup/foxglove/rover_arm.json`.
`arm_aruco:=false` / `arm_keyboard:=false` (dashboard: **Arm marker detection**) turn the
detection off and keep the camera and video.

Known, harmless:
- Mock arm: `arm_solenoid_controller` fails to activate (mock_generic_system rejects the
  solenoid joint's interface); the other controllers and `/arm/joint_states` work.
- `keyboard/*` topics are silent until 3 of the keyboard's markers are in view (DICT_4X4_50,
  15 mm black square, ids 2,1,3,4 = bottom left, top left, bottom right, top right, or
  `keyboard_ids:=`); `aruco/markers` publishes an empty list meanwhile.
- URC 2027 markers (rules 1.d): 4x4_50 everywhere; sizes include the one-cell white border, so the
  keyboard's 2 × 2 cm markers (on its four corners) are a 15 mm black square and the key/keyhole's
  1 × 1 cm are 7.5 mm. Ids aren't published in advance (set on the day: dashboard **Keyboard
  marker ids**). The keyboard is a Redragon K552 (tenkeyless), mounted vertically.
- `keyboard_node` needs 3 markers (`min_markers`): one 15 mm marker, or two on a short side, can
  fit a mirrored pose at ~0.5 m that the reprojection check doesn't catch.
- An empty launch argument (`target_frame:=`) is rejected by `ros2 launch`; pass a frame name.
- In `mode:=sim` the arm's TF, ArUco and keyboard nodes run on sim time: run `tf2_echo` etc. with
  `--ros-args -p use_sim_time:=true` or frames look missing.
- `foxglove_bridge` 3.3 only accepts the `foxglove.sdk.v1` websocket subprotocol (current
  Foxglove apps speak it; scripted clients must too).

## Conventions

- Each package's behaviour is documented in `docs/<topic>.md` and indexed in the README's docs
  table; update both with a change. Launch files carry a usage docstring at the top; keep it true.
- Branches: `main` is the default; work happens on `PreRelease-*` branches.
