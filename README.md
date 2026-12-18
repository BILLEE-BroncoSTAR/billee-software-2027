# BILLEE rover software (URC 2027)

ROS 2 Humble workspace for the BILLEE rover: a six-wheel differential drive on ODESC motor
controllers over CAN, a Gazebo simulation of it, gamepad teleop, and ZED 2i perception.
Dependencies are managed by [pixi](https://pixi.sh) and everything runs in a dev container.

## 1. Open the dev container

Pick the configuration for your machine (VS Code: **Dev Containers: Reopen in Container**):

| Machine | Container | Pixi env |
|---|---|---|
| x86 Linux with an NVIDIA GPU (dev box, ground station) | `desktop-roshumble_dev-x86` (`.devcontainer/devcontainer.json`) | `default` |
| Jetson Orin, JetPack 6.2 / L4T r36.4 (the rover) | `rover-roshumble_l4t-aarch64` (`.devcontainer/l4t/`) | `l4t` |

Host requirements:

- **x86:** Docker, NVIDIA driver, NVIDIA Container Toolkit, an X session (the container runs
  `xhost +local:` on start). Check the driver with `nvidia-smi`, then install the toolkit once:

  ```sh
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
    | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
  sudo apt update && sudo apt install -y nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml   # re-run after a driver upgrade
  sudo systemctl restart docker
  docker run --rm --gpus all ubuntu:22.04 nvidia-smi           # should list your GPU
  ```

  Without this, the image builds but the container fails to start with
  `failed to discover GPU vendor from CDI: no known GPU vendor found`.
- **Jetson:** Docker with the `nvidia` runtime. Do this once, and again after every reflash:

  ```sh
  # nvidia-container installs Docker CE + the nvidia runtime in the background (1-2 min).
  # Don't install Docker yourself first; a leftover docker.sources file breaks that step.
  sudo rm -f /etc/apt/sources.list.d/docker.sources /etc/apt/keyrings/docker.asc
  sudo apt install -y nvidia-container
  journalctl -fu nv-install-docker        # wait for "Docker service installed", then Ctrl-C
  sudo usermod -aG docker "$USER"         # log out and back in
  docker run --rm --runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all ubuntu:22.04 nvidia-smi
  ```

  Without this, the container fails to start with `unknown or invalid runtime name: nvidia`.
  The first image build pulls a ~12.6 GB base and compiles OpenPose.

Without VS Code, `tooling/desktop-ros2` (x86) and `tooling/rover-ros2` (Jetson) take
`build|run|shell` to build and run the same images.

## 2. Build (on every machine you use)

Each machine builds its own workspace: the Jetson, the ground station, or both. Everything runs
from `ros2_ws`. Enter the environment once per terminal, then use plain `colcon` and `ros2`
commands:

```bash
cd ros2_ws
pixi shell -e default        # x86 ground station / dev box. Jetson: -e l4t
pixi run build               # inside the shell: builds with the active env
```

After the **first** build, or any build that adds a package, run
`source install/local_setup.bash` in every shell that was already open, or reopen it.
Otherwise `ros2 launch` fails with `Package 'chassis_bringup' not found`. To run a single command without entering the shell, use `pixi run -e <env> <cmd>`.

On an 8 GB Jetson, a full build can run out of RAM. Use
`pixi run build --parallel-workers 2 --executor sequential`.

## 3. Run

### With the dashboard (ground station)

The BILLEE dashboard ([`BILLEE-dashboard-tool/`](BILLEE-dashboard-tool), a submodule) runs everything below from one web
page on the ground station: pick a mode (Teleop · Drive / Arm / Science, sim, bench test), press
**Run**. It starts both dev containers, brings CAN up, clears ODESC faults, launches the rover and
the ground station, and opens the F´ GDS and Foxglove. Its output panel shows both machines'
terminals. On the ground station **host**, from this repo's root:

```bash
make setup-dash   # once: asks for the Jetson's IP, SSH key to the rover, checks
make start        # the dashboard (http://localhost:7780) and the RCM GDS
```

Details: [BILLEE-dashboard-tool/README.md](BILLEE-dashboard-tool/README.md).

### By hand

The rover's real drivetrain on the **Jetson**, driven from the **ground station**. First-time
setup of both machines (clone, container, build, OpenPose models) is in
[docs/running.md → First-time setup](docs/running.md#first-time-setup).

| Where | Command |
|---|---|
| Jetson host (not the container), once per boot | `cd ~/billee-software-2027 && tooling/can-up` |
| Jetson container | `ros2 launch chassis_bringup rover.launch.py mode:=real camera:=<none\|video\|cloud\|openpose\|both>` |
| Ground-station container | `ros2 launch chassis_bringup ground_station.launch.py use_sim_time:=false view:=<drivetrain\|video\|cloud\|openpose\|both>` |

- The ZED 2i: `camera:=video` is its video alone, `cloud` video + point cloud, `openpose` video +
  OpenPose (the video then shows the skeletons), `both` video + point cloud + OpenPose. Use the
  ground station's `view:=` with the same name (`camera:=none` ↔ `view:=drivetrain`).
- No motors connected: use the virtual bus instead ([docs/running.md → CAN testing without motors](docs/running.md#can-testing-without-motors)).
- On the ground-station **host**, open Foxglove Studio, connect to `ws://localhost:8765`, and
  import the two layouts in `ros2_ws/src/chassis_bringup/foxglove/`: `rover.json` (every mode
  but Teleop · Arm) and `rover_arm.json` (Teleop · Arm: + the RealSense and the arm)
  ([docs/running.md → Foxglove](docs/running.md#foxglove)).
- To drive, hold **LB / L1** on the gamepad and move the two sticks up and down.

Every combination written out (sim or real, with or without ODESCs, each camera mode), the
simulator, a bench test, CAN testing and troubleshooting are in
**[docs/running.md](docs/running.md)**.

## Documentation

Everything the rover runs is documented in [`docs/`](docs):

| Doc | Covers |
|---|---|
| [running.md](docs/running.md) | First-time setup, and every command per machine: sim, real drivetrain, camera modes, Foxglove, CAN, troubleshooting |
| [architecture.md](docs/architecture.md) | How the drivetrain control stack, odometry and TF fit together |
| [launch.md](docs/launch.md) | `chassis_bringup`: every launch file, what it starts, its arguments and configs |
| [odesc.md](docs/odesc.md) | `odesc`: the ODESC `ros2_control` driver, CAN protocol, wheel health, vCAN emulator, board configs (`configs/odesc/`) |
| [robot-model.md](docs/robot-model.md) | `robot_description`: URDF/xacro, meshes, `controllers.yaml` |
| [teleop.md](docs/teleop.md) | `teleop`: gamepad tank drive |
| [navigation.md](docs/navigation.md) | `navigation`: the EKFs and the Nav2 controller/planner servers |
| [people-pose.md](docs/people-pose.md) | `zed_openpose`, `people`, `people_msgs`: ZED 2i point cloud, VIO, OpenPose and gestures (Jetson) |
| [cameras.md](docs/cameras.md) | `camera_stream`: the five CSI cameras; vendored `foxglove_msgs` |
| [arm-camera.md](docs/arm-camera.md) | `arm_vision`, `arm_vision_msgs`: the arm's RealSense D435i (driver, SDK, udev), the RGB-D CV pipeline, ArUco detection, keyboard localization; `arm_description`: the arm URDF with the camera on the rover (Jetson) |
| [arm-moveit.md](docs/arm-moveit.md) | `arm_moveit_config`: MoveIt 2 for the arm: `move_group` in `/arm`, the mock-arm demo, the SRDF and its collision matrix |
| [synthetic-vio.md](docs/synthetic-vio.md) | `zed2i`: synthetic VIO for the sim's EKF |
| [gazebo.md](docs/gazebo.md) | Gazebo rendering, GPU, and model notes |
| [containers.md](docs/containers.md) | Dev containers, Docker images, pixi environments, ZED calibration (`configs/zed/`) |
| [tooling.md](docs/tooling.md) | `tooling/`: `can-up`, `can2.service`, `argus-watchdog` (restarts a wedged camera daemon), `can-clear-faults`, `sim-up`, `desktop-ros2` / `rover-ros2` |
| [cheatsheet.md](docs/cheatsheet.md) | pixi and ROS 2 CLI commands |
| [gnss-plan.md](docs/gnss-plan.md) | Plan (not built yet): ZED-F9P RTK base on the ground station + rover on the Jetson over USB, toward GNSS localization |
| [URC_Rules_2027.pdf](docs/URC_Rules_2027.pdf) | The University Rover Challenge 2027 rules |
| [BILLEE-dashboard-tool/README.md](BILLEE-dashboard-tool/README.md) | The BILLEE dashboard: modes, CAN panel, output, setup (`make setup-dash`, `make start`) |

## Repository layout

```
.devcontainer/     dev container configs (x86 default, l4t/)               docs/containers.md
docker/            Dockerfiles and container setup scripts                  docs/containers.md
configs/odesc/     ODESC board configs (odrivetool backups)                 docs/odesc.md
configs/zed/       ZED factory calibration                                  docs/containers.md
Makefile           make setup-dash / make start: the dashboard              BILLEE-dashboard-tool/README.md
BILLEE-dashboard-tool/ BILLEE dashboard (submodule)                       BILLEE-dashboard-tool/README.md
tooling/           CAN bring-up and fault clearing, Argus watchdog, sim-up, image runners   docs/tooling.md
ros2_ws/pixi.toml  dependencies, environments, `build` task, ROS_DOMAIN_ID
ros2_ws/src/
  chassis_bringup/   launch files: sim, real, rover, ground station, viewers   docs/launch.md
  robot_description/ URDF/xacro, meshes, controllers.yaml                      docs/robot-model.md
  arm_description/   arm URDF (imported from Fusion) + RealSense mount, arm TF docs/arm-camera.md
  arm_moveit_config/ MoveIt 2: move_group, SRDF, mock-arm demo               docs/arm-moveit.md
  odesc/             ros2_control plugin for the ODESC motor controllers       docs/odesc.md
  teleop/            gamepad → cmd_vel                                         docs/teleop.md
  navigation/        EKF pose estimate + Nav2 controller/planner servers       docs/navigation.md
  camera_stream/     CSI cameras → H.264 + JPEG                                docs/cameras.md
  status_light/      blink(1) mode light (idle / teleop / autonomous / arrived) status_light/README.md
  perception/        zed_openpose, people, people_msgs                         docs/people-pose.md
                     arm_vision, arm_vision_msgs (RealSense, ArUco, keyboard)  docs/arm-camera.md
                     zed2i (synthetic VIO)                                     docs/synthetic-vio.md
  third_party/       foxglove_msgs, vendored (VENDORED.md)                     docs/cameras.md
```

Not part of the running rover (no launch file starts them): `ros2_ws/src/comms/` (a GPS node, in
progress), `ros2_ws/src/pxx/` (a motor hardware plugin, in progress), and the `roboclaw_*` git submodules (upstream
RoboClaw drivers, unused by the ODESC drivetrain).
