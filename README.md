# ros2_ws

ROS 2 workspace for PX4 rover/drone integration, RC control, sensing, and collision-stop tuning, and for the rover Terra's own driving
(AutoNav with Nav2 on a saved map).

Terra has **two Raspberry Pi 5s, and both use this one repository**: the companion **Vind-Roz** and **ROZ-NAV2**. There is no separate Nav2 repository.
Which program runs on which computer: see [Services](#services-read-from-both-pis-2026-12-26).

## Environment
- OS target: Ubuntu 24.04
- ROS 2 distro: `jazzy` (`/opt/ros/jazzy`)
- Workspace layout:
  - source: `src/`
  - build artifacts: `build/`
  - install space: `install/`
  - logs: `log/`
- Local helper script: `tools/archive/fake_vo.py` (archived)

## Branching and releases
- Working branch: `main` (there is no `main_dev` any more)
- Latest release tag: **`v1.3.0`** (2026-12-12) — notes in [`releases/v1.3.0.md`](releases/v1.3.0.md).
  Previous: `v1.2.0` (2026-08-01); `release-20260222` / branch `release/2026-02-22` are historical.
- Tools catalogue: [`TOOLS.md`](TOOLS.md) · docs index: [`docs/README.md`](docs/README.md)

## Workspace Package Map (`src/`)
- PX4 interface and messages:
  - `px4_msgs`
  - `px4_ros_com`
  - `px4-ros2-interface-lib/px4_ros2_cpp`
- Vehicle control modes (C++):
  - `rov_manual` (`rov_manual_cpp`)
  - `rov_ext` (`rov_ext_cpp`)
  - `collision_manual_mode`
  - `rov_collision_stop` (`rov_collision_stop_cpp`)
- Rover driving (Terra):
  - `rover_odometry`, `rover_ekf_bridge`, `autonav_mode`: run on the companion
  - `rover_nav2` (Nav2 settings, launch files), `rover_nav_manager` (goals, Start, safety checks): run on ROZ-NAV2
  - `ldlidar_stl_ros2` (D500 lidar driver), `OrbbecSDK_ROS2` (Gemini driver; not in git, installed separately): run on ROZ-NAV2
  - `ground_hazard` (steps, holes, small and hanging obstacles from the Gemini; 2026-12-26: feeds the planner in the SIMULATOR only, `ROVER_NAV2_GROUND=1`, not installed), `rover_preview`, `rover_preview_layers`, `rover_preview_msgs` (route preview): not running as a service
- Python service/control packages:
  - `rc_control`
  - `tfmini_sensor`
  - `vision_streaming`
  - `optical_flow`
  - `obstacle_distance`
  - `arm_drone`

## Main Runtime Nodes
Running on Terra (seen on both Pis, 2026-12-26):

| Computer | Package | Node |
|---|---|---|
| Vind-Roz | `autonav_mode` | `autonav_mode` |
| Vind-Roz | `rover_ekf_bridge` | `rover_ekf_bridge` |
| Vind-Roz | `rover_odometry` | `wheel_odometry_node` |
| Vind-Roz | `rc_control` | `rc_control_node` |
| Vind-Roz | `vision_streaming` | `vision_streaming_node` (FPV camera) |
| ROZ-NAV2 | `rover_nav_manager` | `nav_manager` |
| ROZ-NAV2 | `ldlidar_stl_ros2` | `ldlidar_stl_ros2_node` |
| ROZ-NAV2 | `OrbbecSDK_ROS2` | Gemini driver, in a `component_container` |
| ROZ-NAV2 | standard ROS packages | `depthimage_to_laserscan`, `pointcloud_to_laserscan`, RTAB-Map, the Nav2 servers |

Other programs in the packages (drone, older modes, tools):
- `rc_control`:
  - `rc_control_node`
  - `channel_calibrator`
  - `rc_tool`
  - `sync_params`
- `tfmini_sensor`: `tfmini_node`
- `vision_streaming`: `vision_streaming_node`
- `optical_flow`: `optical_flow_node`
- `obstacle_distance`: `obstacle_distance_node`
- `arm_drone`: `arm_disarm`
- `rov_collision_stop_cpp`: `rov_collision_stop` executable
- `collision_manual_mode`: `collision_manual_node` executable
- `rov_manual_cpp`: `rov_manual` executable
- `rov_ext_cpp`: `rov_ext` executable

## Services (read from both Pis, 2026-12-26)
Look: `systemctl status <name>`; log: `journalctl -u <name>`. Details per service: [`docs/setup_manual.md`](docs/setup_manual.md) Part C.

> **Two cameras, two names (2026-12-26).** **Gemini** = Orbbec Gemini 336L depth camera, on **ROZ-NAV2**, service `rover-camera`, topics `/camera/...`: obstacles,
> collision stop, mapping, position on the map. **FPV camera** = the video camera (now the LG Smart Cam; the See3CAM_CU135 also fits), on the companion **Vind-Roz**, service `vision_streaming`: only the live video in G-Control.

**Companion `Vind-Roz` (over the radio from the PC: 10.5.5.87; on the cable to ROZ-NAV2: 10.10.10.10)**

| Service | At boot | What it does |
|---|---|---|
| `mavlink.router` | on | MAVLink between the flight controller and G-Control |
| `microxrce-agent` | on | flight controller topics in ROS 2 (`/fmu/...`) |
| `rc_control_node` | on | functions on the RC channels (e.g. FPV camera switch) |
| `rover-odometry` | on | wheel speed → `/odom` |
| `rover-autonav-mode` | on | the AutoNav mode, collision stop, disarm guard |
| `rover-ekf-bridge` | on, silent | wheel speed → flight controller, only after "Terra is on the floor" in G-Control |
| `vision_streaming` | on | live video of the FPV camera (LG Smart Cam) to G-Control |
| `wifibroadcast` / `wifibroadcast@drone` | on | WFB radio link |
| `pxlabs-wfb-wifi-guard` | on | sets the radio cards' roles at boot, WFB first |
| `nav2-peer-power` | on | switches ROZ-NAV2 off when the companion is switched off (not on a reboot) |
| `ext5v-logger` | on | logs the 5 V supply |
| `system_files_sync.timer` | on | daily backup of the system files |
| `rover-autonav-watchdog`, `rover-camera`, `rover-scan`, `rover-scan-3d`, `rover-nav2`, `tfmini` | off | not used here (Gemini and scans run on ROZ-NAV2; `tfmini` is for the drone) |

**`ROZ-NAV2` (10.10.10.11, only on the cable: first log in to the companion, then `ssh roz@10.10.10.11`)**

| Service | At boot | What it does |
|---|---|---|
| `rover-camera` | on | Gemini 336L depth camera (obstacles, collision stop, mapping, position); not the video |
| `rover-lidar` | on | D500 lidar → `/scan_lidar` |
| `rover-scan` | on | Gemini depth image → `/scan`, used by the collision stop |
| `rover-scan-3d` | on | height-aware `/scan_3d` from the Gemini |
| `rover-loc-auto` (user service) | on | finds the position on the saved map by itself; starts RTAB-Map, the manager and Nav2 |
| `rover-map-job` (user service) | on, ends by itself | continues making a map after a power cut |
| `ext5v-logger` | on | logs the 5 V supply of this Pi |
| `rover-nav2` | off | the older Nav2 start; **Nav2 has no service of its own now**, `rover-loc-auto` starts it when the position is valid |

User services: `systemctl --user status rover-loc-auto`, `journalctl --user -u rover-loc-auto`. The companion's services (`rover-odometry`, `rover-autonav-mode`,
`rover-ekf-bridge`, MAVLink, WFB ...) are masked on ROZ-NAV2, so that they can never run twice.

## Important Config Files
- RC mapping: `src/rc_control/config/rc_mapping.yaml`
- FPV camera switch params (video, not the Gemini): `src/rc_control/camera_sw_params.yaml`
- Collision tuning: `src/rov_collision_stop/config/tune-20250910-104016.yaml`
- Indoor collision reference: `src/rov_collision_stop/config/indoor_ref.yaml`

## Build And Source
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Quick Verification
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 pkg list | rg "rc_control|tfmini_sensor|vision_streaming|rov_collision_stop_cpp|rov_manual_cpp|rov_ext_cpp|px4_ros_com|px4_msgs"
```

## Current Collision Tuning (2026-02-22)
- File: `src/rov_collision_stop/config/tune-20250910-104016.yaml`
- Updates:
  - `pre_brake_level`: `0.9 -> 0.5`
  - `slow_zone_m`: `2.0 -> 1.5`

## Typical Workflow
```bash
git checkout main
git pull --ff-only
# make changes
git add <files>
git commit -m "your message"
git push origin main
```

## Release Workflow
```bash
# from the work branch (now: map-create) after validation and installing
git checkout main
git merge --ff-only map-create
git push origin main
```
