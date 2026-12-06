# GNSS plan: ZED-F9P over USB (rover + ground station)

**Status: plan only, nothing implemented yet** (written 2026-12-06). The goal is GNSS
localization: an RTK base on the ground station and a rover receiver on the Jetson, feeding
`/gps` into the global EKF and Nav2. When this is built, the how-to moves to `docs/gnss.md`.

Hardware: SparkFun GPS-RTK-SMA Breakout, ZED-F9P (Qwiic), SparkFun 16481. It is a dual-band
(L1/L2), multi-constellation receiver that works as a **base** (sends corrections) or a **rover**
(uses them). Its USB-C port is always active; Linux sees it as USB ID `1546:01a9`.

## Architecture: RTK base on the ground station, rover on the Jetson

```
Ground station (x86)                              Rover (Jetson)
ZED-F9P ──USB──▶ ublox_dgnss (base)               ZED-F9P ◀──USB──▶ ublox_dgnss (rover)
                 survey-in, then RTCM3 out                         RTCM in → RTK fix
                 publishes /base/rtcm ──── ROS 2 over the radio ───▶ /base/rtcm
                                                                   ├─▶ /gps (NavSatFix)
                                                                   └─▶ fix status, accuracy
```

The corrections ride the ROS 2 link we already have (`ROS_DOMAIN_ID=42` over the radio), so no
second radio is needed. RTCM at 1 Hz is a few hundred bytes to about 1 KB a second.

## Driver: `ublox_dgnss` (aussierobots)

Recommended over our own `ros2_ws/src/comms/GpsNode.cpp`.

- **Packages:** on RoboStack for Humble: `ros-humble-ublox-dgnss` (0.7.5), `rtcm-msgs` and
  `ntrip-client` exist for the Jetson (aarch64), so they are a `pixi.toml` addition, not a source
  build.
- **Connection:** it talks to the receiver directly over USB (libusb), not through
  `/dev/ttyACM*`.
- **Configuration:** every receiver setting is a ROS parameter named after its u-blox key
  (`CFG_RATE_MEAS`, `CFG_TMODE_MODE`, ...). Settings are applied in the receiver's RAM and
  re-sent whenever the board is plugged in, so nothing has to be saved on the receiver.
- **Base and rover:** it ships a matched pair of launch files for a fixed base and a rover.
  - **Base** (`ublox_fb+r_base.launch.py`): surveys in (`CFG_TMODE_MODE` 1), then sends RTCM
    1005, 1077, 1087, 1097, 1127 and 1230 over USB. The node publishes them on `/base/rtcm`
    (`rtcm_msgs/Message`; the topic is `rtcm` in namespace `base`).
  - **Rover** (`ublox_fb+r_rover.launch.py`): subscribes to `/ntrip_client/rtcm`, remapped to
    `/base/rtcm`, and writes the corrections into the receiver. It publishes `/ubx_nav_pvt`,
    `/ubx_nav_hp_pos_llh`, `/ubx_nav_cov`, `/ubx_nav_rel_pos_ned`, `/ubx_nav_status`, and so on.
- **NavSatFix:** `ublox_nav_sat_fix_hp_node` builds a `NavSatFix` on `/fix` from
  `/ubx_nav_hp_pos_llh`, `/ubx_nav_cov` and `/ubx_nav_status`. Remap it to `/gps`, which the
  Foxglove GPS map and the sim on `shelby/global-ekf` already use.
- **Two boards on one machine:** the `DEVICE_SERIAL_STRING` parameter picks a specific board
  (programmed in u-center as `CFG-USB-SERIAL_NO_STRx`). Not needed with one board per machine.
- **Fallback:** `ublox_gps` (KumarRobotics, serial over `/dev/ttyACM0`) is also packaged for
  Humble.

`comms/GpsNode.cpp` is a hand-written UBX parser that no launch file starts. Its serial device is
hard-coded to `"test"`, and its message IDs don't match its payload structs (NAV-POSLLH is class
0x01 id 0x02; 0x01 0x36 is NAV-COV). Retire it rather than fix it.

## Accuracy: what RTK does and doesn't give us

A survey-in base makes the rover **precise relative to the base** (centimetres once RTK is
fixed). The whole solution is still **offset by however wrong the base's own position is**. URC
gives targets as absolute WGS 84 coordinates (rules 3.d.v), and there is no internet at the
competition site (rules §2), so NTRIP or PPP can't remove that offset there.

- **Why it matters:** Astronaut Assistance (rules 1.e.v) requires stopping within **3 m** of a
  given coordinate, and Delivery (1.c.iv) says working GNSS is essential.
- **Why RTK still helps:** a smooth, low-noise position for the EKF and Nav2, and consistent
  positions between waypoints the team records itself.
- **Mitigations:**
  - run a long survey-in at setup (minutes, not the 60 s default) with a tight accuracy limit;
  - or survey the base spot once, then use fixed mode with that position;
  - measure our standalone and base-to-rover error ourselves before trusting either number.

## Hardware checklist

- [ ] **Two boards**, one per machine. Confirm we have two.
- [ ] **Two multi-band L1/L2 antennas with ground planes.** The bare board has none; SparkFun's
      GPS-RTK-SMA Kit (KIT-18292) bundles one.
- [ ] **Two USB-C cables.**
- [ ] **Rover antenna:** mounted high, with a clear sky view, away from the radio antenna and
      the motors.
- [ ] **Base antenna:** clear sky view, fixed position. Rules 2.c.iv limit base-station antennas
      to 3 m high and within 5 m of the C2 station; that rule is written for comms antennas, so
      check whether it covers a GNSS antenna.
- [ ] **Firmware:** check it in u-center and update to the current high-precision (HPG) release.

## Phases

### Phase 0: bench test (no repo changes)

1. Plug one board into the testbed Jetson: `lsusb` should show `1546:01a9`.
2. Add a udev rule: `ATTRS{idVendor}=="1546", ATTRS{idProduct}=="01a9", MODE="0666",
   ENV{ID_MM_DEVICE_IGNORE}="1"` (the last part keeps ModemManager off it).
3. Run the rover launch with no corrections and confirm a standalone fix outdoors.
4. Repeat on the ground station with the base launch: watch the survey-in finish and RTCM come
   out on `/base/rtcm`.
5. With both running, check that the rover reports an RTK float, then fixed, solution in
   `/ubx_nav_pvt` (`carrSoln`).

### Phase 1: integrate the driver

- **Dependencies:** add `ros-humble-ublox-dgnss`, `ros-humble-ublox-nav-sat-fix-hp-node` and
  `ros-humble-rtcm-msgs` to `ros2_ws/pixi.toml`, both environments.
- **udev rule:** add `docker/ublox_udev.sh`, like `docker/realsense_udev.sh`. Both dev
  containers already run `--privileged` with `/dev` mounted, so USB access works.
- **Launch files:**
  - `rover.launch.py gnss:=auto|true|false`: start the rover driver when an F9P is on USB (the
    `arm_camera:=auto` pattern); publishes `/gps`.
  - `ground_station.launch.py gnss_base:=...`: the base driver, survey-in or fixed position.
- **Dashboard:** a GNSS setting, plus a status readout for fix type (none / 3D / RTK float /
  RTK fixed), estimated accuracy and survey-in progress.
- **Docs and cleanup:** `docs/gnss.md`, a row in the README's docs table, and retire
  `comms/GpsNode`.

### Phase 2: localization

- **Start from `shelby/global-ekf`:** it already has the sim pieces: a Gazebo NavSat sensor on
  `/gps`, and `navsat_transform_node` feeding `/odometry/gps` into a global EKF on `map`. The
  real `/gps` plugs into the same pipeline.
- **Heading is the hard part:** `navsat_transform` needs one, and a single-antenna F9P only
  knows heading while moving. Options:
  - (a) the ZED 2i's IMU and magnetometer, which may be disturbed near the motors;
  - (b) heading from the ZED's visual-inertial odometry, plus GNSS course-over-ground when
    moving;
  - (c) a second F9P and antenna on the rover as a "moving base" for true dual-antenna heading
    (`ublox_dgnss` has `ublox_mb+r_*` launch files; the two boards are linked over UART2).
- **Nav2:** convert target coordinates to map positions with robot_localization's `fromLL`
  service.

### Phase 3: operations

- Waypoint entry on the dashboard in decimal degrees, degrees-decimal-minutes or
  degrees-minutes-seconds (rules 3.d.v), converted to Nav2 goals.
- Log the base's surveyed position for each event.

## Open decisions

1. **Base mode:** survey-in every time, or survey once and use fixed mode?
2. **Heading source:** ZED magnetometer, VIO, or a second board and antenna for dual-antenna
   heading?
3. **Antennas:** do we have L1/L2 multi-band antennas, or do they need ordering?
4. **Topic name:** keep `/gps` as the rover's `NavSatFix` topic, to match the sim and the
   Foxglove map?

## Sources

- SparkFun GPS-RTK-SMA Breakout (ZED-F9P):
  https://www.sparkfun.com/sparkfun-gps-rtk-sma-breakout-zed-f9p-qwiic.html
- SparkFun GPS-RTK-SMA Kit: https://www.sparkfun.com/sparkfun-gps-rtk-sma-kit.html
- DigiKey listing (16481): https://www.digikey.com/en/products/detail/sparkfun-electronics/16481/12178437
- aussierobots/ublox_dgnss: https://github.com/aussierobots/ublox_dgnss (README,
  `ublox_fb+r_base.launch.py`, `ublox_fb+r_rover.launch.py`, `ublox_dgnss_node.cpp`)
- ublox_dgnss on index.ros.org: https://index.ros.org/r/ublox_dgnss/
- ublox_gps (KumarRobotics): https://index.ros.org/p/ublox_gps/
- SparkFun, Setting up a Rover/Base RTK system:
  https://learn.sparkfun.com/tutorials/setting-up-a-rover-base-rtk-system/setting-up-a-temporary-base
- SparkFun community, which RTCM messages to enable:
  https://community.sparkfun.com/t/which-rtcm-messages-should-i-enable/37231
- ZED-F9P Integration Manual:
  https://core-electronics.com.au/attachments/localcontent/ZED-F9P_Integration_Manual_994432cec37.pdf
- URC 2027 rules: [URC_Rules_2027.pdf](URC_Rules_2027.pdf), sections 1.c.iv, 1.e.v, 2.c.iv, 3.d.v
