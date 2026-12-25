# Tools — AutoNav repo (`ros2_ws`)

Every script in `tools/` and `systemd/`, catalogued 2026-12-12. ESC, companion-system and relay tools
are in the other repo: **`codex-work/TOOLS.md`** (Companion_Computer_Pxlabs).

Run from the repo root (`cd ~/ros2_ws`) with ROS sourced:
`source /opt/ros/jazzy/setup.bash && source install/setup.bash`. Live stack = `ROS_DOMAIN_ID` 0,
bag replays = 42. Most tools import shared constants from `tools/rover_diag.py` — change a constant
there, never in a copy.

## Safety classes

| Class | Meaning | Before running |
|---|---|---|
| 🟢 **READ** | Subscribes only. Commands nothing, never arms | Nothing |
| 🟡 **HOST** | Restarts services on the machine it runs on | Know what it restarts |
| 🟠 **FC** | Writes PX4 parameters, selects a mode, or arms | ⛔ Explicit operator yes for any parameter write. `set_param.py` refuses while armed |
| 🔴 **MOTION** | Publishes `/cmd_vel` into AutoNav — **the rover drives** once armed | Clear floor/corridor, operator present, **hand on the kill switch (RC ch12, not ch8)**, `rover-ekf-bridge` running, `nav2` not commanding at the same time. The operator arms by RC; the scripts never arm unless stated |

Host column: **VR** = Vind-Roz companion (FC links, odometry, AutoNav mode) · **NAV2** = ROZ-NAV2
(Gemini, scans, Nav2) · **any** = any machine on the DDS domain.

## 1. Pre-run checks and system health

| Tool | Class | Host | What it does · how to run |
|---|---|---|---|
| `preflight_scan_check.py` | 🟢 READ | any | Mirrors the collision reflex (±20° corridor) on live `/scan`: does it see what is in front? Run parked, before arming. `python3 tools/preflight_scan_check.py [seconds]` |
| `field_measure.py` | 🟢 READ | VR | Field measurement harness — preflight and measurement routines, ends with a *suggested* value and its evidence; never writes. `python3 tools/field_measure.py preflight` |
| `autonav_chain_check.py` | 🟠 FC | VR | Traces registration → mode select → arming over DDS, stage by stage. Default selects the mode only; **`--arm` arms — wheels off the ground** |
| `autonav_registration_watchdog.py` | 🟡 HOST | VR | Re-registers the AutoNav mode after an FC reboot by restarting `rover-autonav-mode` — **only while disarmed**, rate-limited. Commands nothing to the vehicle. (Not installed as a unit; `sudoers.d/rover-autonav-watchdog` exists for it) |
| `dds_setmode.py` | 🟠 FC | VR | Sends `DO_SET_MODE` (main/sub) over DDS and reports nav/arming state |
| `camera_restart_check.py` | 🟡 HOST | **NAV2** | After restarting `rover-camera`: proves depth/colour actually stream (`is-active` does not) |
| `l2_watch.py` | 🟢 READ | any | Live ESC power/RPM + FC mode/arming; `esc_online_flags` 15 = all four VESCs |
| `cpu_catcher.sh` | 🟢 READ | VR / NAV2 | Samples `/proc` every second and records the command line + parent chain of any short CPU spike |

## 2. Parameters

| Tool | Class | Host | What it does |
|---|---|---|---|
| `set_param.py` | 🟢 / 🟠 FC | VR | `NAME` reads, `NAME VALUE` writes with readback, over MAVLink tcp:5760 (parameters are not on DDS). Refuses while armed. Writes are **RAM only** — save with `codex-work/bldc_can/diag/param_save.py`. REAL32 only — INT32 params via `diag/set_param_int.py` |
| `dump_params.py` | 🟢 READ | VR | Every PX4 parameter to a timestamped QGC-loadable `.params` → `~/fc_param_backups/` |

## 3. Drive tests — the test ladder (🔴 MOTION)

All of these select AutoNav and publish `/cmd_vel`; the operator arms by RC. Requirements and pass
criteria: `docs/autonav_reference.md` §12, `docs/autonomy_plan.md`.

| Tool | What it tests · default |
|---|---|
| `l2_test.py` | L2: AutoNav mode I/O, forward/turn/stop sequence. `--live` for tuning sessions |
| `s1_kill_test.py` | S1: kill switch (ch12) while armed in AutoNav. 0.15 m/s, 12 s bound. ⚠️ PX4 kill ≠ disarm |
| `s2_sensor_loss_test.py` | S2: kills `/scan` while driving — forward blocked within 0.5 s? Stops the scan service (on the scan host), so restart the Gemini (`rover-camera`) → scan after |
| `s2_stands_test.py` | S2 stands phase: does the reflex *act* on a real setpoint (wheels up) |
| `collision_standoff_test.py` | Drives at a wall until the reflex fires: stops ≥ 300 mm short? 0.08 m/s |
| `speed_command_test.py` | Commanded vs achieved speed. 0.05 m/s, 20 s |
| `t2_straight_goal_test.py` | T2: straight goal down a clear corridor, arrive within 0.20 m. 2 m at 0.08 m/s (✅ passed 09-16, corridor only) |

## 4. Recorders — driven by the operator on RC (🟢 READ)

| Tool | What it records |
|---|---|
| `manual_drive_log.py` | Per-wheel response while driven manually, with the addr-10 sign inversion applied |
| `wheel_erpm_log.py` | Per-wheel ERPM during a straight manual drive (crawl under-read / deadband) |
| `odom_scale_measure.py` | `erpm_to_ms` against a tape-measured straight drive. ⛔ the scale is closed at 0.003900 — quote any result with its speed |
| `throttle_ladder_record.py` | Open-loop throttle ladder in Manual: speed at each throttle (for `RO_MAX_THR_SPEED`). `--out ladder.json` |
| `yaw_response_log.py` | Achieved body yaw rate vs wheel effort, per motion burst; run alongside `l2_test.py --live` |

## 5. Perception and geometry (🟢 READ)

| Tool | Host | What it does |
|---|---|---|
| `wall_probe.py` | any | RANSAC line fit of `/scan` to a flat wall — absolute geometric reference. 40 scans, ±20° |
| `cam_mount_probe.py` | any | Gemini pitch/roll from gravity (`/camera/accel/sample`), 60 s. ⛔ the mount is closed (G0, 09-11) |
| `depth_align_watch.py` | **NAV2** | Catches unaligned depth frames (`align_mode:=SW`) that break RTAB-Map localization. `--minutes 30` |

## 6. Maps (🟢 READ, offline)

| Tool | What it does |
|---|---|
| `map_review.py` | Renders an RTAB-Map `.db` cloud for the operator to recognise the room (strips the rover's own body). `python3 tools/map_review.py ~/rover_data/maps/house_map_v4.db` |
| `grid_review.py` | Assembles and inspects the 2D occupancy grid in the same `.db` — what the planner consumes |
| `preview_fixture_run.sh` + `preview_fixture_check.py` | Offline acceptance fixture for the **motion-free route preview** (`rover_nav2` `nav2_preview.yaml`, checks from `src/rover_preview` `core.py`). Run **`tools/preview_fixture_run.sh`**: it forces `ROS_DOMAIN_ID=42` + localhost discovery, starts the planner in its own process group, runs the checks and **proves nothing is left running**. Fakes a D500-like lidar with a wall plus an exclusion mask. Checks: strict vs permissive pass, LIDAR-observed vs PROVISIONAL, occupied goal → 206 PRECHECK with 0 planner calls, exclusion detour, unknown survives the mask, every arc ≥ 0.30 m, zero `/cmd_vel` and `/fmu/in/*` publishers. `--smooth` = comparison with the Smac smoother on. ⛔ **The check script refuses to run outside domain 42 / LOCALHOST** (fake TF + `/scan_lidar`). 10/10 on 12-21. Handoff §6: `~/pxlabs_docs/codex/PREVIEW_NAV2_HANDOFF_2026-12-21.md` |
| `preview_projection_fixture.py` | Offline fixture for the preview **projection node** (`ros2 run rover_preview projection_node`, step 2: PX4 GPS → ENU `map`, publishes `map→odom` ONLY while ALIGNED). Fakes PX4 topics + wheel odom, starts a fresh node per scenario in its own process group: default heading source never aligns, missing limits fail closed, aligns to GPS truth (0.5 cm), estimator reset / GPS degraded / frozen PX4 time invalidate with new epochs, the TF stops while invalidated, refuses beside another `map→odom` publisher, never crashes. ⛔ **Refuses outside `ROS_DOMAIN_ID=42` + LOCALHOST.** Run: source ROS + `install/setup.bash`, export both vars, `python3 tools/preview_projection_fixture.py` (~2 min). 10/10 on 12-21 |
| `preview_e2e_fixture.py` | **End-to-end** preview test: fake PX4 + fake D500 → real `projection_node` (map→odom) → real preview planner/costmap (no test TF) → real `preview_request` CLI with QGC-style NDJSON. Checks an observed goal (strict, ends at the pin), a goal in a wall (206 PRECHECK), an **exclusion detour** (mask reaches the costmap, no route point inside), a shadow goal (provisional), outside the boundary, projection stopped (POSE_INVALID), isolation, nothing left running. ⛔ **Refuses outside domain 42 / LOCALHOST.** Needs `colcon build --packages-select rover_preview` first. ~4 min. 8/8 on 12-22 |

## 7. Library and units

| File | What it is |
|---|---|
| `tools/rover_diag.py` | Shared rulers and constants (ERPM sign map, `erpm_to_ms`, …). Import, don't copy |
| `systemd/install_rover_units.sh` | 🟡 HOST — installs the rover units (`mkunit()` + whole files in `systemd/`), leaves `rover-ekf-bridge` and `rover-nav2` **disabled** |
| `systemd/rover-nav2.service`, `systemd/rover-scan-3d.service` | Unit files copied verbatim by the installer (now live on ROZ-NAV2) |

## 8. Archived — `tools/archive/`

| File | Why |
|---|---|
| `fake_vo.py` | 2025-08-16 experiment: publishes **fake** visual odometry to `/fmu/in/vehicle_visual_odometry` at 30 Hz. ⛔ It feeds the FC's EKF invented motion — never run it on the vehicle |
