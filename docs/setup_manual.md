# Vind-Roz — Setup & Operations Manual

> **Rev. 2026-08-09.** How to bring this rover up from nothing, what every running node is, and how
> to verify each stage. Procedural. For *why* the numbers are what they are, see
> [`autonav_reference.md`](autonav_reference.md).
>
> **Reading the status marks:**
> ✅ verified on this vehicle · ⚠️ recorded but not re-verified recently · 📋 standard procedure,
> **not yet performed on this vehicle** — verify before relying on it.
>
> **This manual is expected to grow.** Part F is a stub list of the sections still to be written
> (map creation, QGC map integration, mission execution).

| Part | Contents |
|---|---|
| [A](#part-a--flight-controller-px4) | Flight controller (PX4) — firmware, airframe, calibration, **parameter changelog (A7)** |
| [B](#part-b--companion-computer) | Companion computer — OS, workspace, build |
| [C](#part-c--node-inventory) | Node inventory — every service, its job, parameters and topics · **PX4 external modes (C10)** |
| [D](#part-d--bring-up-and-verification) | Bring-up and verification |
| [E](#part-e--routine-operations) | Routine operations |
| [F](#part-f--not-yet-written) | Not yet written |

---

# Part A — Flight controller (PX4)

## A1. Firmware

| Item | Value |
|---|---|
| Board | Custom Pixhawk 6X-RT (in-house PCB, **not** Holybro) |
| Target | `px4_fmu-v6xrt` |
| Version | `pxlabs-v1.17.0-2.0.0`, commit `a52c38b07d` |
| Source | `~/PX4-Autopilot`, remote `pxlabs`, branch `pxlabs-fw` ✅ **this is the real firmware source** |

```bash
cd ~/PX4-Autopilot
git fetch pxlabs && git checkout pxlabs-fw
make px4_fmu-v6xrt_default          # build
make px4_fmu-v6xrt_default upload   # flash over USB
```

⚠️ The FC is shared with an aerial drone on a different airframe. **Any parameter changed for the
rover must be reverted before flight.** Changes that fall into this category are marked 🚁 below.

## A2. Airframe

Rover, differential (skid-steer). Sets `RO_*` parameters and the differential rover module.

## A3. Sensor calibration

Do these in QGroundControl → Vehicle Setup → Sensors, **with the rover on level ground and
disarmed.** Order matters: gyro first, then accel, then level, then mag.

| Step | Procedure | Status |
|---|---|---|
| **Gyro** | Leave completely still, ~10 s | 📋 |
| **Accelerometer** | Six orientations as prompted | 📋 |
| **Level horizon** | Rover level, on its wheels | 📋 |
| **Magnetometer** | Rotate through all axes | 📋 ⚠️ **see A4** |
| **RC** | Full-range sweep of every stick and switch | 📋 |

> 🔴 **The magnetometer on this vehicle is suspect.** It is a single internal BMM350 inside a metal
> body, and it is the only sensor that observes yaw indoors. Measured against a wall, the fused
> EKF yaw invented **+23.23° in 21 seconds** on a stationary rover. Calibrating it may not fix that,
> and the rover does **not** depend on it — heading comes from the Gemini's gyro
> (`autonav_reference.md` §6). Calibrate it for the drone's sake, not the rover's.

### Verifying a calibration

```bash
python3 ~/ros2_ws/tools/set_param.py CAL_GYRO0_ZOFF      # read one
vcgencmd get_throttled                                    # 0x0 = clean power
```

`tools/set_param.py NAME [value]` reads and writes any PX4 parameter over MAVLink (`tcp:5760`) and
**refuses while armed** ✅. Parameters are not exposed over DDS at all, so this is the only route
from the companion.

## A4. Rover control parameters

✅ Read off the FC 2026-08-08 and re-verified. **Re-read after every FC reboot.**

```
RO_YAW_RATE_P     0.08        RO_MAX_THR_SPEED   0.6    m/s
RO_YAW_RATE_I     0.0         RO_YAW_P           2.0
RO_YAW_RATE_CORR  1.8         RO_SPEED_LIM       0.70   m/s
RO_YAW_RATE_LIM   85.9        ⚠ deg/s, NOT rad/s
```

> 🔴 **`RO_YAW_RATE_I = 0` is deliberate** — integral windup was half the cause of the yaw problem.
> Never restore 0.1.
> 🔴 **`RO_YAW_RATE_LIM` is in deg/s.** It was once set to 0.5 believing rad/s, which is 6× below the
> measurement deadband, and every yaw command in Acro came out exactly zero.

## A5. Estimator and interface parameters

| Parameter | Value | Meaning |
|---|---|---|
| `EKF2_MAG_TYPE` | 1 | magnetometer in use 🚁 |
| `EKF2_GPS_CTRL` | 7 | all GPS aiding bits on 🚁 |
| `EKF2_EV_CTRL` | 4 | external vision: **velocity only**. `9` = pos+yaw is the target for VIO |
| `EKF2_IMU_CTRL` | 7 | |

## A6. Serial ports

| Port | Use | Baud |
|---|---|---|
| `ttyAMA0` | MAVLink → mavlink-router | 921600 |
| `ttyAMA1` | free | — |
| `ttyAMA2` | TFmini rangefinder | 115200 |
| `ttyAMA3` | STL-19 lidar (not fitted) | 230400 |
| `ttyAMA4` | **uXRCE-DDS agent** | 921600 |

## A7. Parameter changelog — what was changed, and the test that justified it

**Every deliberate FC parameter change on this vehicle, with its evidence.** Append here when you
change one; a value without a reason becomes undeletable folklore.

### Rover control (`RO_*`) — airframe-specific, does **not** affect the drone

| Date | Parameter | Was → Now | Test / evidence |
|---|---|---|---|
| 08-02 | `RO_MAX_THR_SPEED` | 3.0 → **0.6** | Firmware doc: *"speed at maximum throttle"*, m/s. Drivetrain measured at 0.58–0.60 m/s. It divides the feedforward in **both** the speed and yaw-rate loops, so FF was **5× too small**. |
| 08-02 | `RO_YAW_RATE_LIM` | 0.5 → 28.6 → **85.9** | 🔴 Unit is **deg/s, not rad/s**. 0.5 meant 0.0087 rad/s — 6× *below* the 3 deg/s measurement deadband `RO_YAW_RATE_TH` — so in Acro every yaw command was zeroed. **Measured: 1820 armed Acro samples, flat 0.0000 output.** Final 85.9 = 1.50 rad/s, matched to the usable band. |
| 08-02 | `RO_YAW_RATE_CORR` | 1.0 → 3.0 → **1.8** | Firmware doc recommends >1 for skid-steer friction. Final 1.8 set for the ~1.2 rad/s design point, the middle of the usable band. |
| 08-02 | `RO_YAW_RATE_P` | → **0.08** | Highest gain that does not hunt across the friction deadband. |
| 08-02 | `RO_YAW_RATE_I` | → **0.0** | 🔴 **The windup source.** One of the two causes of #20 (with the friction deadband). **Never restore 0.1.** |
| **08-14** | `RO_DECEL_LIM` | −1 (off) → 0.5 → 🔴 **REVERTED to −1** | 🔴🔴 **THIS CHANGE CAUSED A HARD WALL HIT IN MANUAL DRIVE, SAME DAY.** Set on the belief it was auto-mode-only ("waypoint slowdown"). **It is not** — see the box below. ⛔ **DO NOT RE-APPLY without reading it.** |
| **08-14** | `RO_ACCEL_LIM` | −1 (off) → 0.3 → 🔴 **REVERTED to −1** | Same fault, same revert. The 0.3 soft start also ramps the **manual stick**, 0→full over 2.0 s, which invites over-sticking. |
| **08-14** | `RO_SPEED_LIM` | 0.70 → 0.60 → **REVERTED to 0.70** | Reverted at operator instruction with the other two ("change all to old value"). ⚠️ **This one was NOT implicated** — it only acts in POSCTL (`DifferentialManualMode::position()`), not Manual. Reverting restores the real P3 defect: setpoints in **0.60–0.70 saturate full throttle**. → `px4_param_audit.md` P3 |

> 🔴🔴 **THE 08-14 SLEW-LIMIT INCIDENT — READ BEFORE TOUCHING `RO_ACCEL_LIM` / `RO_DECEL_LIM`**
>
> **`RO_ACCEL_LIM` and `RO_DECEL_LIM` ACT IN MANUAL MODE. They are NOT auto-only.** I set them
> believing the firmware doc's "approaching waypoints in auto modes" described their whole scope,
> and the rover hit a wall hard under RC on the operator's next drive.
>
> **The path, verified in source** (`~/PX4-Autopilot`, `a52c38b07d`):
> `control_mode.cpp:55` — `NAVIGATION_STATE_MANUAL` sets `flag_control_allocation_enabled = true`
> → `RoverDifferential.cpp:154` — so `DifferentialActControl::updateActControl()` **runs in Manual**
> → `DifferentialActControl.cpp:75` — which slew-limits the **raw stick throttle** through
> `RoverControl::throttleControl(..., RO_ACCEL_LIM, RO_DECEL_LIM, RO_MAX_THR_SPEED, dt)`
> → `RoverControl.cpp:59` — decel slew = **`RO_DECEL_LIM / RO_MAX_THR_SPEED`** = 0.5/0.60 = 0.833 /s.
>
> 🔑 **THE EFFECT: RELEASING THE STICK NO LONGER STOPS THE ROVER.** With both at −1, line 70
> (`setForcedValue`) passes the stick **straight to the motors** — centre the stick and the motors
> cut instantly. With them set, the throttle **ramps down over up to 1.2 s while still driving**.
> At the ~0.9 m/s this rover actually reaches that is ~0.5 m of *powered* travel after "stop",
> **on top of** the ~0.30 m mechanical coast — roughly **3× the manual stopping distance**, with no
> change in how the stick feels and **no reflex protection, because the reflex gates AutoNav
> setpoints, not the operator.**
>
> 🔑 **THE METHOD ERROR, which is the transferable part:** I reasoned about the parameters from
> their *documented purpose* instead of tracing **which controllers each `nav_state` enables**. A
> rover param is not scoped by its description — it is scoped by the `flag_control_*_enabled` bits.
> ⛔ **Before changing any `RO_*`, grep `control_mode.cpp` for every mode that enables the controller
> that reads it, and check `DifferentialActControl` explicitly — allocation is enabled in EVERY
> manual mode.** Relatedly: "not yet verified on the vehicle" is **not** the same as "not yet
> active". These were live on the operator's next stick input.
>
> ⚠️ **`tools/set_param.py` writes RAM ONLY.** The revert above is RAM until `param save` runs —
> **and an unsaved revert means a reboot silently restores the values that caused the crash.**
> **Always finish with `param save`, then verify AFTER a reboot you have proven happened.**
| 08-02 | `RO_YAW_P` | → **2.0** | Applied with the final tune. |
| 08-02 | `RO_SPEED_LIM` | → **0.70** | m/s. |

⚠️ `RO_YAW_RATE_LIM` is **not referenced by `DifferentialRateControl`** at all — only by
`DifferentialManualMode` and the ackermann modules. It never constrained the AutoNav path where the
runaway occurred. An older note claiming otherwise assumed rad/s *and* assumed it applied; neither
was true. Full derivation: `rover_yaw_response.md` §3 and §5.

### UAVCAN ESC output (`UAVCAN_EC_*`) — rover-only, drives the four VESCs

| Date | Parameter | Was → Now | Test / evidence |
|---|---|---|---|
| **09-04** | `UAVCAN_EC_MIN1..4` | 10 → **110** | 🔴 **Full reverse stopped all four wheels.** PX4 has **no disarmed parameter** (the `UAVCAN_EC` output block defines only min/max/failsafe), so `_disarmed_value` stays **0** and is sent whenever disarmed; the VESC fork guards `if (raw < 100) stop`. `MIN = 10` at full reverse falls under the same guard, and **the guard cannot tell disarmed(0) from full-reverse(10)**. 110 clears it with margin (100 exactly = zero margin). Forward (8191) was never affected — the "stop" code and full reverse sit at the **same end** of the 0–8191 scale. |
| **09-04** | `UAVCAN_EC_MAX1..4` | 8191 → **8082** | ⛔ **Changed ONLY to keep neutral correct — do not revert this without also reverting MIN.** `110 + 8082 = 8192`, so neutral = **exactly 4096**, the value the VESC assumes. Raising MIN alone puts neutral at 4150 (+1.3%) which is inside the VESC's ±2% deadband but consumes **65% of it**; the symmetric form removes the deadband dependence entirely. Costs ~1.3% of range per end, invisible because PX4 already clamps at full stick. |

> ✅ **MEASURED, armed on stands, before → after.** Full reverse went from **0 rpm / 0.00 A on all four**
> to **−1514 / −1513 / −1568 / −1534 ERPM at 3.1–4.5 A**, matching full forward's magnitudes
> (+1511 / +1515 / +1580 / +1534). **Neutral was re-checked and is unchanged: 0 rpm, 0.00 A** — the
> creep risk the symmetric fix exists to prevent did not materialise. `esc_errorcount` was `0 = NONE`
> throughout; there was never a VESC fault. ⚠️ **Verified on stands, unloaded — not yet driven.**
>
> ⏭ **The proper fix is on the VESC side:** subscribe to `safety.ArmingStatus`, which PX4 already
> broadcasts, and delete the `<100` band. 🔴 **ORDERING HAZARD — that band is currently what stops the
> motors when disarmed; removing it before the arming subscription works would delete the disarmed
> stop.** Full record, measurement method and RC calibration: **`rc_configuration.md`**.

### Estimator (`EKF2_*`) — 🚁 **shared with the drone**

| Parameter | Value | Status |
|---|---|---|
| `EKF2_MAG_TYPE` | 1 | **as-found, not changed by us.** Magnetometer in use — a suspect for the yaw fault (§A3) |
| `EKF2_GPS_CTRL` | 7 | **as-found.** All GPS aiding bits on; the other yaw-fault suspect |
| `EKF2_EV_CTRL` | 4 | **as-found.** External vision = velocity only. `9` (pos+yaw) is the target for the VIO route |
| `EKF2_IMU_CTRL` | 7 | **as-found** |

> ⚠️ **None of the `EKF2_*` values above were changed by us** — they are what the FC reports. Do not
> read this table as a change history for them.
>
> 🚁 **When you do change one, it affects the drone.** `EKF2_*` and sensor calibration are shared;
> `RO_*` are rover-airframe-only. Any `EKF2_MAG_TYPE=5` or `EKF2_GPS_CTRL=0` test for the yaw fault
> **must be reverted before flight** — record the change here with its revert state.

### ⚠️ Gaps in this record

- **Pre-2026-08-01 history is unknown.** Parameters changed before the yaw investigation have no
  recorded justification.
- **Sensor calibration has no record at all** on this airframe (§A3 is marked 📋 for that reason).
- Values must be **re-read after every FC reboot** — they have not always survived one.

```bash
python3 ~/ros2_ws/tools/set_param.py RO_YAW_RATE_P          # read
python3 ~/ros2_ws/tools/set_param.py RO_YAW_RATE_P 0.08     # write (refuses while armed)
```

## A8. DDS topic bridge

Topics crossing FC ↔ ROS 2 are declared in
`~/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml`. Adding one requires a **firmware
rebuild and flash**.

⏭ `vehicle_angular_velocity` is present but **commented out at line 60**. Enabling it would give
three fused IMUs at 397.9 Hz and decouple odometry from the Gemini — see `autonav_reference.md` §6.

---

# Part B — Companion computer

## B1. Baseline

| Item | Value |
|---|---|
| Host | `Vind-Roz`, Raspberry Pi 5, 8 GB |
| OS | Ubuntu 24.04.1 aarch64, kernel 6.8.0-1048-raspi |
| ROS | ROS 2 Jazzy, Python 3.12.3 |
| Workspace | `~/ros2_ws`, branch `main` |

> ⚠️ **The boot clock is wrong until NTP steps it.** `uptime -s`, `who -b` and unit timestamps
> disagree across a boot — do not correlate journals across one.
> ⚠️ **sudo needs a password:** `printf '<pw>\n' | sudo -S <cmd>`

## B2. Dependencies

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-rtabmap-ros ros-jazzy-nav2-bringup \
                 ros-jazzy-depthimage-to-laserscan ros-jazzy-pointcloud-to-laserscan \
                 ros-jazzy-tf2-ros python3-pymavlink
```

| Component | Version | Notes |
|---|---|---|
| RTAB-Map | 0.22 | |
| MicroXRCEAgent | v3.0.0-2 | |
| mavlink-router | c20337b | |
| px4-ros2-interface-lib | release/1.17 | |

### Third-party sources under `src/` that are **gitignored**

Vendoring these would add hundreds of megabytes and bury our own history, so they are cloned rather
than committed. **Recorded here so a workspace can be reproduced exactly** — promote to real git
submodules when convenient.

| Package | Path | Source | Pin |
|---|---|---|---|
| `OrbbecSDK_ROS2` | `src/OrbbecSDK_ROS2/` | `github.com/orbbec/OrbbecSDK_ROS2.git` | commit `ec6bc228b79656449bea289f2967a2f44ce52c57`, SDK 2.9.3, ~201 MB |
| `ldlidar_stl_ros2` | `src/ldlidar_stl_ros2/` | nested git repo, untracked | **pending re-integration** — on return the lidar owns `/scan` and `depth_to_scan` remaps to `/scan_depth` |

> 🔴 **LOCAL PATCH — NOT UPSTREAM. RE-APPLY AFTER ANY RE-CLONE.**
> `~/codex-work/orbbec_unaligned_depth_guard_20260808.patch` (todo #26). **Because the clone is
> gitignored, a fresh checkout silently loses this and the RTAB-Map abort returns.**
>
> The launch default is `align_mode:=SW`, so depth is aligned to colour in software. When a frameset
> arrives without a usable colour frame the wrapper skips alignment — then publishes the still-native
> **1280×800** depth frame on `/camera/depth/image_raw` anyway, where everything downstream assumes
> the aligned 640×360. RTAB-Map asserts depth ≤ colour in `Memory.cpp::createSignature()` and
> **aborts the process**, killing localization outright. Upstream guards `logFrameInfoOnce()` against
> exactly this case — but only the *logging*, not the *publishing*.
>
> The patch adds `isDepthAlignedToTarget()` and drops both the depth image and the point cloud for
> such a frameset, with a throttled WARN so the drop is never silent. `/camera/depth/image_unaligned`
> still carries the native frame, which is what that topic is for. No effect when `depth_registration`
> is off. **Measured: 1 h 23 m with 0 aborts, against ~13 min before.**

## B3. Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Single package after an edit:

```bash
colcon build --packages-select rover_odometry --symlink-install
sudo systemctl restart rover-odometry
```

> 🔴 **`rover-odometry` has `StartLimitBurst=10`.** A crash-looping deploy latches `failed` and stops
> retrying — clear it with `sudo systemctl reset-failed rover-odometry` before starting again.

## B4. ⚠️ Config files that are NOT loaded at runtime

`config/rover_odometry.yaml` is **installed but never read.** The unit runs `ros2 run` with no
`--params-file`, so **only the `declare_parameter` defaults in the node take effect.** Editing the
yaml alone changes nothing. Keep both in sync; change the node default when you want a new value to
apply. The same trap may exist for other packages — check the unit's `ExecStart` before assuming a
yaml is live.

---

# Part C — Node inventory

## C1. Service summary

> **Two cameras, two names (2026-12-26).** **Gemini** = Orbbec Gemini 336L depth camera, on **ROZ-NAV2**, service `rover-camera`, topics `/camera/...`: obstacles,
> collision stop, mapping, position on the map. **FPV camera** = the video camera (now the LG Smart Cam; the See3CAM_CU135 also fits), on the companion **Vind-Roz**, service `vision_streaming`: only the live video in G-Control.

**Two computers (2026-12-26): the complete list for both is in [`../README.md`](../README.md) → Services.** The Gemini (`rover-camera`) and scan units run on ROZ-NAV2.

| Service | State | Purpose |
|---|---|---|
| `rover-camera` | ✅ enabled on ROZ-NAV2, disabled on the companion | Orbbec Gemini 336L wrapper — depth, colour, IMU, point cloud |
| `rover-scan` | ✅ enabled on ROZ-NAV2, disabled on the companion | depth image → `/scan` **and** the `base_link→camera_link` TF |
| `rover-scan-3d` | ✅ enabled on ROZ-NAV2, disabled on the companion | height-aware `/scan_3d`, runs *alongside* `rover-scan` |
| `rover-odometry` | ✅ enabled | VESC eRPM → `/odom` + `odom→base_link` TF |
| `rover-autonav-mode` | ✅ enabled | PX4 custom mode "AutoNav" + the collision reflex |
| `rover-nav2` | **disabled on purpose** | the six Nav2 servers — this is what publishes `/cmd_vel`, i.e. what MOVES the rover. Older start by hand (C6b); for drives on a saved map `rover-loc-auto` on ROZ-NAV2 starts Nav2 |
| `rc_control_node` | ✅ enabled | RC-channel actions: FPV camera switch, shutdown |
| `microxrce-agent` | ✅ enabled | uXRCE-DDS bridge on `ttyAMA4` |
| `mavlink.router` | ✅ enabled | MAVLink fan-out, incl. `tcp:5760` |
| `vision_streaming` | ✅ enabled, running | FPV H.264 stream |
| `rover-ekf-bridge` | ✅ enabled since 2026-12-26, **silent until the floor is confirmed** (C10.3) | EV → PX4; wheels-up limit-cycle hazard |
| `tfmini` | **disabled** | ⚠️ **must be enabled for the DRONE** |

## C2. `rover-camera`

```
ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_accel:=true enable_gyro:=true enable_point_cloud:=true \
  point_cloud_decimation_filter_factor:=3 depth_registration:=true \
  color_width:=640 color_height:=360 color_fps:=30 depth_fps:=30
```

| Setting | Value | Why |
|---|---|---|
| `depth_registration` | true | RTAB-Map RGB-D needs depth in the colour frame. **Forces depth to 640×360** and the colour intrinsics |
| `color 640×360` | | keeps 16:9 and the full colour FOV — **640×480 would not** |
| `point_cloud_decimation_filter_factor` | 3 | full-res cloud ran at 10 Hz / 3.37 MB; this gives ~22 Hz / 0.37 MB |
| `color_fps` / `depth_fps` | 30 | ⚠️ **pin to 15/15 while recording a bag** (SD ceiling 27.4 MB/s), then revert |

**Key topics:** `/camera/color/image_raw` · `/camera/depth/image_raw` · `/camera/depth/points` ·
`/camera/color/camera_info` · `/camera/gyro/sample` (195 Hz) · `/camera/accel/sample`

⚠️ **`ros2 param set` does nothing** for the decimation — the live lever is the **service**
`/camera/set_point_cloud_decimation`.

## C3. `rover-scan` — `launch/depth_to_scan.launch.py`

> 🔴 **`is-active` IS NOT EVIDENCE FOR THIS UNIT, because it launches TWO nodes.** The unit's main
> process is the *launch*. Kill `depthimage_to_laserscan_node` alone — which `tools/s2_sensor_loss_test.py`
> does deliberately — and the launch survives on its other child, the `static_transform_publisher`.
> systemd therefore sees a perfectly healthy unit: **`Restart=always` never fires, `is-active` says
> `active`, and `/scan` is silent indefinitely.** This cost 10 minutes of a dead sensor on 2026-08-11.
>
> **After any test that kills the scan node:** `sudo systemctl restart rover-scan`, then **verify `/scan`
> is actually publishing** (subscribe to it — do not read a unit state). The same trap applies to any
> multi-node launch unit; `rover-camera` has its own version of it (§D2).

Two nodes:

**`static_transform_publisher`** — publishes `base_link → camera_link` from launch arguments
`cam_x/y/z`, `cam_yaw/pitch/roll`. Current (2026-12-19 front remount, `a6fe477`): `(0.331, 0.0475, 0.332)`, pitch 0.0315, roll 0 rad. (Was `(0.000, 0.000, 0.305)`, pitch 0.0406 → 0.0251, roll 0.0100 → −0.0078.) → `rover_geometry.md` §2.
⚠️ **The service runs on ROZ-NAV2 (`10.10.10.11`)**; restarting it needs sudo there. Sync the launch file first (`git push roz@10.10.10.11:ros2_ws main:sync-from-companion`, then `git merge --ff-only sync-from-companion` on ROZ-NAV2).
⛔ This is the **only** source of that transform — never repoint this service at `/scan_3d`.

**`depthimage_to_laserscan_node`**

| Parameter | Value |
|---|---|
| `scan_height` | 40 |
| `scan_time` | 0.033 |
| `range_min` | 0.3 (below the 336L's usable floor) |
| `range_max` | 5.0 |
| `output_frame` | `camera_depth_frame` |

## C4. `rover-scan-3d` — `launch/cloud_to_scan.launch.py`

`pointcloud_to_laserscan` → **`/scan_3d`**, in parallel with `/scan`. Height-aware, and 12× steadier
close in (6 mm vs 74 mm). **Publishes no TF.** ⚠️ Contains the rover's own top plate by design —
every consumer must reject its own footprint.

## C5. `rover-odometry` — `wheel_odometry_node`

VESC eRPM from `/fmu/out/esc_status` → `/odom` + `odom→base_link` TF.

| Parameter | Default | Note |
|---|---|---|
| `erpm_to_ms` | **0.003900** | ground-distance scale, includes measured slip |
| `track_width` | 0.31 | m, hub to hub |
| `wheel_signs` | `[-1,1,1,1]` | only address 10 reports inverted |
| `left_addresses` / `right_addresses` | `[11,13]` / `[10,12]` | |
| `deadband_erpm` | 5.0 | |
| `esc_timeout` | 0.30 | s |
| **`yaw_source`** | **`camera_gyro`** | `camera_gyro` → `gyro` → `wheels` fallback chain |
| `camera_gyro_topic` | `/camera/gyro/sample` | |
| `camera_gyro_timeout` | 0.3 | s (~58 missed samples at 195 Hz) |
| `camera_gyro_max_gap` | 0.05 | s — larger stamp gaps are counted, **not integrated** |
| `camera_bias_window` | 12.0 | s of at-rest samples in the rolling bias mean |
| `camera_bias_min_samples` | 400 | refuses to integrate on a thinner estimate |
| `publish_at_rest` | true | emits zero-velocity when dozing ESCs would otherwise silence `/odom` |

**Expected startup log:**

```
wheel odometry up: ... yaw_source=camera_gyro
camera gyro unavailable — falling back to FC attitude     <- normal, pre-bias
camera gyro TF locked: base_link <- camera_gyro_optical_frame
camera gyro bias established: +0.69 deg/s from 400 at-rest samples
heading source: CAMERA GYRO (336L, bias-corrected)
```

⚠️ `/odom` is **RELIABLE** QoS — a BEST_EFFORT subscriber reads zero and mimics a dead topic.

## C6. `rover-autonav-mode` — `autonav_mode`

PX4 custom mode registered via `px4_ros2`. Publishes speed + yaw-rate setpoints, and **hosts the
collision reflex in its executor** — so the reflex is *not* independent of the companion, and
perception loss fails safe.

| Parameter | Default | Meaning |
|---|---|---|
| `collision.enabled` | true | |
| `collision.stop_distance` | 0.35 m | |
| `collision.clear_distance` | 0.50 m | hysteresis |
| `collision.sector_half_angle` | 0.35 rad | |
| `collision.corridor_half_width` | 0.275 m | plate half-width + heading margin |
| `collision.front_overhang` | 0.337 m | makes thresholds mean **bumper** clearance. 🔴 **STALE since the 12-19 front remount** (nominal ~0.038 m) — reflex stops ~0.30 m early until re-measured + rebuilt |
| `collision.footprint_front` | 0.345 m | |
| `collision.footprint_half_width` | 0.225 m | |
| `collision.footprint_margin` | 0.06 m | |
| `collision.blocked_yaw_rate` | 0.3 rad/s | |
| `collision.scan_timeout` | 0.5 s | |
| `collision.require_scan` | true | **no scan ⇒ no forward permission** |
| `collision.scan_topic` | `/scan` | ⏭ `/scan_3d` is the candidate, not yet switched |

Internal limits: `kMaxSpeed 0.8 m/s`, `kMaxYawRate 1.0 rad/s`, `kCmdVelTimeout 0.5 s`.

## C6b. `rover-nav2` — the Nav2 stack *(added 2026-09-20)*

Six stock Nav2 C++ servers, launched by `rover_nav2/nav2_forward.launch.py`: `controller_server`
(DWB), `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother` and
`lifecycle_manager`. Numbered C6b rather than C7 so the existing C7-C10 references stay valid.

⛔ **Not enabled at boot, deliberately** (`rover-ekf-bridge` is since 2026-12-26, but silent: C10.3). This unit is what
publishes `/cmd_vel`, so it is what moves the rover. Start it for a run and stop it after:

```
sudo systemctl start rover-nav2     # on the floor, for a run
sudo systemctl stop  rover-nav2
```

🔑 **A restart of this unit IS the "clear both costmaps" step** — both costmaps come up empty.
Stale marks from a previous run are why a run deviates from its first cycle.

| Property | Value | Why |
|---|---|---|
| params | `nav2_forward_flat.yaml` via `Environment=NAV2_PARAMS=` | the armed-run config. ⛔ never `nav2_forward.yaml` armed — voxel layer active = sustained max-rate spin (09-17) |
| override | `sudo systemctl edit rover-nav2` → `Environment=NAV2_PARAMS=/path.yaml` | one drop-in, no file edit |
| rebuild needed? | **no** | the installed config path is a symlink into `src/`; edit the YAML, restart the unit |
| `Restart=` | `on-failure` | a crash stops the rover anyway (C6 `kCmdVelTimeout` 0.5 s) and the replacement has no goal. A clean exit means the operator stopped it |
| `Wants=` | `rover-camera` (Gemini), scan, odometry, autonav-mode | Nav2 needs `/scan`, `/odom` and the `odom` TF frame or both costmaps sit at "Timed out waiting for transform" |

⛔ **DWB reads critic `scale` and `sim_time` at initialise** — a live `ros2 param set` does nothing.
Edit the YAML, restart the unit.

Unit file lives at `ros2_ws/systemd/rover-nav2.service`; `install_rover_units.sh` copies it and every
other whole-file unit in that directory, then leaves it disabled.

## C6c. `rover_nav_manager` — map-frame navigation commands *(added 2026-12-24 — ⚠️ BUILT + TESTED OFFLINE, NOT DEPLOYED)*

G-Control drives map-frame AutoNav through `rover-map` (companion, `codex-work/scripts/rover_map`) →
ssh → a file spool (`~/.nav_manager`) on ROZ-NAV2 → this node → Nav2 `navigate_to_pose`, one goal per step.
The rules live in `rover_nav_manager/core.py`, which has no ROS in it and is unit-tested. The full
command contract, written for WSL, is `~/pxlabs_docs/codex/outbox/2026-12-23_rover_map_contract.md` →
"Navigation".

**Commands:**
- `plan-preview`: a path, no driving.
- `goto-load` / `mission-load`: store and validate only; never drives; works disarmed.
- `nav-start`: the only command that drives.
- `nav-stop`: stop now and keep the job.
- `nav-cancel`: stop and drop the job.
- `nav-status`: status. `nav-watch`: status and the keep-alive.

**Rules:**
- **Start sequence (Vinoth 12-24):** arming and entering AutoNav never drive. Start needs PX4 **armed
  AND in AutoNav**, localised on the loaded map (a fresh pose AND a map match RTAB-Map ACCEPTED in the last
  5 s, `fix_max_age_s`, from its `/info`; a published pose alone is not enough, 12-24), and `eph` ≤ 3.0 m.
- **What "localised" means (`localisation.py`, 12-24, after the Codex review):**
  - 3 accepted matches in a row that ALL agree, over ≥ 1 s, compared through odometry (0.30 m / 15°).
  - Any later match that jumps more than that, an RTAB-Map restart, a second RTAB-Map, `/info` or
    `/localization_pose` silent for 2.5 s (longest gap on replays: 1.9 s), 5 s without a match, or a TF pose that is not the matched one ⇒ not localised ⇒ stop. Then 3 new matches are needed.
  - ⚠️ It cannot catch a place that looks the same and matches consistently: the operator confirms the
    rover marker on the map before the first Start.
- **The setup is checked, not assumed (asked every 1 s, an answer older than 4 s counts as none, `setup_problem`):** RTAB-Map's `database_path` and the map
  server's `yaml_filename` must name the manager's map; `autonav_mode` must run with the permit required at
  ≤ 0.30 m/s and the position wait on. Anything else, or no answer, refuses Start and stops a drive.
  ⚠️ Only the map NAME is compared: replacing a map by another under the same name is not noticed.
- **Position line (12-25, `position.py`):** one answer for GPS and saved map, never blended; the operator selects indoor or
  outdoor per mission (only the map source is connected). `position` in nav-status and in `rover-map live`: `finding` /
  `valid` / `estimated` (wheels only, ≤ 20 s and ≤ 3 m, never drivable) / `invalid`. Works without Nav2, PX4 or arming.
  Replayed drive: right map found after 7 s; `house_map_v4` and `Bench_Test1` 0 of 156 frames matched.
- **Show the position without AutoNav:** `rover-map loc-start <map>` / `loc-status` / `loc-stop` (RTAB-Map on a copy of the
  map + the manager with `display_only`: no goal, no permit, every Start refused). About one core on ROZ-NAV2; starts by
  itself (next point). Logs and job file: ROZ-NAV2 `~/.cache/rover_loc`. `loc-stop` before AutoNav on a map.
- **Ready for a Start from G-Control (12-25, ⬜ offline only, NOT installed):** on ROZ-NAV2 the empty file `~/.config/rover_autonav/drive` is the
  switch (`touch` = on, delete = off; takes effect at the next `loc-start` or power-on). With it, and only on a map whose G-Control Accept covers exactly
  these files, `loc_job.py` also starts Nav2 (`tools/nav2_when_placed.py`: waits for a valid position, ends if a Nav2 server dies, then
  `loc_auto` starts it again) and the manager no longer runs with `display_only`. Not accepted, changed since, or no switch → display as before
  (`display_why` in `job.json`). It never moves by itself: Start in G-Control, armed, in AutoNav. Nav2 log: `~/.cache/rover_loc/nav2.log`.
  Tests: `tools/test_drive_ready.sh` (whole chain) and `src/rover_nav_manager/test/offline/drive_sim.py` (simulated rover drives on the real map, with
  boxes). Found there: `default_server_timeout` 20 ms aborted drives on a busy Pi → 1000 ms in `nav2_map_overlay.yaml`. Route planner for a vehicle that cannot pivot (Smac Hybrid + pure pursuit): simulated drives in the large room pass, also around a box; ⬜ no route yet through the narrow door passage. Watch live: `tools/drive_view.sh start | stop`, Foxglove, port 8767 (simulation only).
- **Position that starts by itself (12-25, `tools/loc_auto.py`, user service `rover-loc-auto` on ROZ-NAV2; ✅ installed 12-25 09:35;
  log: `journalctl --user -u rover-loc-auto`; ✅ real power-on 12-25 10:07, see below; ⬜ power-cut test):** waits for Gemini + lidar + wheels, tries the operator-accepted
  maps (last used first, all compared; two fit = asks), restarts after a crash (3 in 10 min = gives up with the reason).
  `loc-stop` = off until the next boot; `loc-start <map>` = only that map. A recording or a build pauses it. `phase` in
  `loc-status` and in `live` → `loc` says which of these it is. Tests: `tools/test_loc_auto.py`, `test_loc_job.sh`,
  `test_loc_service.sh`.
  First real power-on (12-25): started by itself, but `valid` only after 633 s, for two reasons. (1) ROZ-NAV2 has no
  battery clock and ran 24 min slow for 252 s, so RTAB-Map refused every wheel pose and the search ended in a false
  `no_map_match`. ✅ Fix installed 12-25 10:30 (⬜ prove it with a second power-on): `waiting_for: ["clock"]` until both Pis agree within 1 s, and
  `systemd/roz-nav2-timesyncd.conf` (replaces `/etc/systemd/timesyncd.conf.d/10-companion.conf` there) retries every
  ≤ 32 s. (2) After that the Gemini, parked 0.46 m from furniture, found no match until the rover was turned ~31°.
- **Map creation by itself (12-25, `tools/map_job.py` + `map_clean.py`; ⬜ offline tests only, NOT installed, no real build yet):**
  `rover-map record-start <label> --purpose map` → drive → `record-stop` → build → remove obstacle cells the rover's body
  (shrunk 8 cm) drove over → cleaned image, sha256 fixed. `map-create-status` says the stage; `map-create <bag> <map>`
  retries a failed one without driving again. Continues alone after a power cut (`systemd/rover-map-job.service`).
  Job file `~/rover_data/maps/<map>.job.json`, log `<map>.job.log`. Existing maps are never overwritten.
  On `Indoor_House_nocrop` the cleaning finds 14 cells, 13 of them in the upper doorway.
- **Last place remembered (12-25, `loc_auto.py`; ✅ installed 11:18, back by itself ~11 s after a build-type pause; ⬜ after a power-off):** after a pause (map build, recording), a
  crash or a restart within the same power-on, RTAB-Map starts at the last confirmed place moved on by the wheels. Reason:
  with a close or blocked Gemini view it finds no first match, and the lidar only gets its turn after one. Replayed with
  a useless picture (`reloc_Indoor_House_2`): no hint 0/20 frames matched; right hint 25/25 by lidar, ≤ 0.2 m from the
  camera run; hint 0.3 m + 8° off 11/15; 20° off 7/7; 0.6 m off 0/8; other room 0/27. With the real picture a wrong hint
  is corrected (12/13). ⚠️ One recording, one wrong room: a look-alike room could still pass.
  After a power-off or a wheel odometry restart it is only a `guess` in `loc-status`: the rover may have been carried, and a
  whole-map search by lidar alone is NOT proof (parked by the cabinet: 90 % fit there, 84 % in another room). The operator
  confirms with `rover-map loc-here <map> <x> <y> <yaw>`; the lidar still has to agree. ✅ `loc-here` live since 12-25 12:00.
  ✅ Fixed 12-25 12:16 (`keep()` in `loc_auto.py`): a `loc-here` given while the position was `valid` could be ignored, because
  the old position was saved once more before its job stopped. Checked live: `start_from: operator`.
- **Live for G-Control since 12-25 12:00:** `loc-here`, `nav-watch` with `hb` (the beat's number comes back, so a late status
  cannot pass as fresh), `map-create`, `map-create-status`, `map-create-stop`, `record-start --purpose map|test`. ⬜ A real
  recording with a purpose. ✅ 12:30: `rover-map-job.service` (continue after a power cut) enabled, `zones-get/put`, `map-accept`.
- **Test-drive judging (12-25, `map_job.py test`, ✅ installed 12-25 13:05, tried on real recordings; ⬜ first drive from G-Control):** starts by itself
  after `record-stop` of a recording made with `--purpose test --map <map>`; by hand `rover-map map-test <bag> <map>`. Stage
  `testing` ≈ the length of the drive + 45 s; the live position pauses meanwhile. It is `map_eval.sh` on `visicp`, so the PASS RULE below
  is unchanged. 🔄 12-25 13:55, operator: **one mapping drive → zones → Accept is enough.** Test drives
  are optional: `warning` (`not_tested`, `weak_recognition`) and `weak_spots` inform, nothing blocks. `rover-map pass-rule [50-100]`.
  - **Counting drives** are `runs` in `<map>.reloc.json`; `loc_auto.py` needs only the operator's yes. A failure
    (`never_matched`, `too_many_lost`) only warns; it is healed by two later passes (then moved to `older`).
  - Too short to judge (`too_few_frames`, `other`) or a replay that died / was stopped does not count against the map.
  - A judged recording is not judged again (`already_judged`); the map's own recording never counts (`own_recording`).
  - Results stay in `~/rover_data/map_eval/test_<map>_<bag>/`. Tests: `tools/test_map_drive.py`.
- **Wheel odometry restart (12-25):** a step the rover cannot make, or a gap > 1 s, voids the matches at once
  (`odometry_reset`). Before, the pose moved by metres and stayed `valid` until the next match.
- **No-go zones (12-25, `nogo.py`; the balcony door is GLASS, the lidar can't see it):** `nogo.json` beside the map
  export, drawn on that exact image (sha256), then `tools/nogo_mask.py <map dir>`. Every map needs the file; `zones: []`
  = none needed. Three layers: a KeepoutFilter before inflation in BOTH costmaps (`nav2_map_overlay.yaml`); the manager
  refuses Start unless the planner's own costmap shows every zone, and goals within 0.46 m; the body touching a zone
  stops the drive (`in_nogo_zone`: drive out in Manual). ⚠️ All of it relies on localisation being right.
- **Zones from G-Control (`tools/map_zones.py`, ✅ installed 12-25 12:30; ⬜ first zone drawn in G-Control):** `rover-map zones-get <map>` /
  `zones-put <map>` read and save `nogo.json` on ROZ-NAV2 and make the mask (same code as `nogo_mask.py`; same mask for the
  four approved zones). Refused, nothing changed: picture changed (`sha_mismatch`), crossing or outside the picture
  (`bad_polygon`), on a cell the rover drove over (`zone_on_cleaned_cell`), a drive in progress (`navigation_running`), no zones
  without "no glass here" (`no_glass_needed`). `rover-map map-accept <map>`: the operator's yes, only from `ready`. A zone edit
  puts an accepted map back to `ready`, but the live position keeps working: zones do not change how a place is recognised.
- **No motion before Nav2 accepts the goal:** the permit starts only then, and only while that is the ONLY
  live goal on Nav2's own status topic (another client's goal withdraws it too). After a goal ends, the next one
  waits 2 s (`QUIET_S`): Nav2's smoother still sends the old speed for up to 1.6 s. So a mission pauses ~2 s per stop. An old goal that will not end ⇒ `goal_not_settled` after 3 s, no motion.
  Driving stops on the same rule and holds until a new Start. It fails closed. ⛔ The
  companion never arms.
- **Keep the plan after a stop (like PX4 Mission):**
  - Every stop keeps the job and its current step: leaving AutoNav, disarm, link lost, position bad,
    lost or recovered, a Nav2 failure, `nav-stop`.
  - Start = continue: re-plan from where the rover is to the current step's goal, or restart a wait in
    full.
  - Never resumes by itself.
  - The job is dropped only by a new load, `nav-cancel`, or a manager restart.
- **Start guard (Codex R14-1):**
  - `stop_seq` in status: +1 on every stop or cancel (no-ops too) and on every safety stop. It starts at
    a random value per manager start.
  - `nav-start` takes `{plan_id, stop_seq, epoch, sha256}` on stdin and refuses `stale_start` / `plan_changed`. So a
    Stop that overtakes an older Start always wins.
  - `plan_id` is unique per load.
  - **✅ Installed 12-25 12:16:** `nav-start` also takes `epoch` and `sha256` from the position line the operator
    saw. Position lost, jumped or restarted since → `position_changed`; another map image → `map_changed`; both answer with
    the current values.
  - ✅ **Installed 12-25 14:27 (Codex F2): all four are REQUIRED**, for a first Start, a continue and a re-target: one missing,
    or stdin empty or late → `guard_missing` with `needs`, nothing moves. A plan belongs to the accepted map version it was loaded on:
    another version since → `map_changed`, load it again. A `plan_id` is used once (`plan_id_used`).
- **Only what was accepted is driven on (✅ installed 12-25 14:27; Codex F3; `rover_nav_manager/revision.py`):** `map-accept` stores ONE record,
  `accepted_revision` in `<map>.reloc.json`: sha256 of the map file, picture, yaml (scale, origin) and zones, taken under the
  same lock as `zones-put`. The nav manager compares it with what is loaded, before Start and every second while driving:
  `map_not_accepted`, `map_changed_since_accept`, `zones_changed_since_accept`, `map_not_verified`. ⚠️ Whoever starts the manager for driving
  must pass `map_db_sha256` = the sha256 of the file RTAB-Map was given (`loc_job.py` does). Start looks at the files again at that
  moment. Another RTAB-Map than the first one seen → `map_not_verified` until the manager restarts. `map-accept` takes `zones_id` (from `zones-get` /
  `zones-put`) and refuses zones the operator has not seen (`zones_changed`); ⬜ make it required when G-Control sends it. Showing the position needs no record: maps accepted
  before this keep their live position, but need a new Accept before AutoNav. A map file swapped behind the same size and date is no longer loaded.
  - **`loc` and `position` agree (✅ installed 12-25; Codex review 2):** in `rover-map live` the newer position decides the
    phase on the same map image; without a position, or on another image, `loc` is never `valid`. The first 2-3 s of a stream say `lost`,
    `not_synchronised` until wheel poses arrive. Words from before a reboot
    are not used. `loc_job.py` no longer accepts a position without a map identity.
- **Keep-alive:** one `nav-watch` session, one line per heartbeat. 5 s
  without one ⇒ `holding link_lost`. Beat `<hb>:<ack>` (✅ 12-25 12:30): renews only if `ack` is an answer of this
  connection that left less than 3 s ago, so a beat held up on the link cannot keep the rover driving. ✅ **Installed 12-25
  14:27 (Codex F1; G-Control has changed over):** `nav-status`, beats without a colon and beat numbers that do not count up renew nothing; Start no longer
  renews it either: without a proven link in the last 5 s it is refused (`no_link`). The lease counts from when
  the proved answer LEFT the rover (`keepalive` holds that CLOCK_MONOTONIC time), so link dead → hold is 5 s at most (1.5 m at
  0.30 m/s), also after a frozen manager wakes up; the collision reflex and the RC work all that time. ⚠️ Known: two G-Controls at
  once share one lease, and a client that acknowledges answers it never got would be believed.
- ⚠️ **Known (12-25, also before the new gate, 24 of 24 tries offline):** a new goal + Start within ~3 s of a Start ends in `goal_not_settled`: no motion,
  Start again. ⬜ Safe, but a nuisance when re-targeting quickly.
- 🔑 **After `colcon build rover_nav_manager` on ROZ-NAV2 the running manager is still the old one:** restarting `rover-loc-auto` alone adopts it.
  `loc_job.py stop` counts as the operator's stop (`operator_stop`); set the wish back to `auto`, or power-cycle. Check the start time of `nav_manager`.
- **Speed cap:** 0.30 m/s, through Nav2's speed limit.

**Guaranteed stops live in `autonav_mode` (C6), downstream of Nav2, not here:**
- **Motion permit** (`motion_permit.required`): `/nav_manager/motion_permit` at 10 Hz only while a leg
  is driven. Without it, `/cmd_vel` is zeroed within 0.3 s. That covers a dead manager, a lost cancel
  or an orphaned goal. The 0.3 s counts from the permit's own stamp (⚠️ needs both Pis' clocks
  in sync), each goal has its own permit id, a stop sends `revoke`, and a `/cmd_vel` older than the current
  permit never passes (`motion_permit.hpp`, 12-24).
- **Position wait** (`position_wait.enabled`, `position_wait.hpp`): zero output above `eph` 3.5 m, or
  when the position is stale or invalid. Release only after ≤ 3.0 m for 3 s. PX4 drops to Land at 5 m
  and the rover holds its last throttle (autonav_reference §10), so that throttle must already be zero.
- 🔴 **PX4 Hold is NOT a stop indoors (12-25, read in `a52c38b07d` + live flags, not tried armed):** for a rover Hold needs a valid local AND global
  position (`mode_requirements.cpp:119-120`). Live indoors: both invalid. Armed, the switch to Hold is then REFUSED
  (`UserModeIntention.cpp:64`) and the rover stays in AutoNav. Indoors stop with G-Control Stop, RC → Manual (sticks in the middle) or the kill ch12.
  So "Hold when the position is lost" (operator's idea, 12-25) has to be our own wait, ⬜ to build: (1) zero speed at once, already live
  (position wait, 0.55 s disarmed); (2) not back after N seconds (proposal 3), or PX4 fell to Land / Descend by itself: companion switches to Manual
  while the sticks are in the middle, which needs no position and gives throttle 0; (3) a firmware fix (motors to zero in Land / Descend /
  Termination) was proposed and ⛔ declined by the operator 12-25: the FC firmware is not to be changed.
- 🔴 **The companion hangs while driving (operator's question 12-25; read in `a52c38b07d`, ⬜ not tried armed; part A froze only the sender, not
  `autonav_mode`):** the companion sends a SPEED, the FC makes the throttle. `DifferentialSpeedControl.cpp` has no timeout: it keeps the last
  speed. PX4 calls the mode unresponsive after 4 missed checks of 300 ms (`externalChecks.cpp:256-278`), ~1.2-1.5 s (≈ 0.45 m at 0.30 m/s). Then the
  fallback: Hold and Return need a position, else Land / Descend, where `DifferentialActControl` keeps the last throttle. ✅ **Corrected by the
  simulator 12-25: not without end.** The rover counts as landed in Land / Descend and PX4 disarms after `COM_DISARM_LAND` (2 s): 3.3-3.4 s from the
  last command to motors off (≈ 1 m at 0.30 m/s, plus rolling out). G-Control Stop goes through the companion too: only RC → Manual (sticks in the middle) or kill ch12 stop it.
  ⛔ **A firmware fix was declined by the operator 12-25 (FC firmware stays as it is), so this risk stays open:** AutoNav only with a person holding the
  transmitter, kill ch12 ready. ROZ-NAV2 hanging is covered: `autonav_mode` goes to zero within 0.3 s.
- ✅ **Disarm guard (`disarm_guard.hpp`; INSTALLED 12-25 16:38, operator yes; on in `map_nav.yaml`; ✅ real rover, armed in AutoNav, STANDING STILL on the floor, program frozen: disarmed after 1.11 s, reason failsafe, 0 rpm, stayed disarmed, `tools/autonav_disarm_standing.py`; ⬜ not yet tried while driving): PX4 disarms ~1.1 s after the companion goes
  silent**, no firmware change (operator prefers disarm). AutoNav registers with `replaceInternalMode(OFFBOARD)`, so PX4's offboard signal check applies
  to it; the control loop sends `/fmu/in/offboard_control_mode` after each finished cycle. Silent for `COM_OF_LOSS_T` (1 s) with `COM_OBL_RC_ACT` = 7
  → disarm. The guard withholds the heartbeat when the position is bad for `disarm_guard.position_lost_s` (3 s; output zero from the first
  moment), when PX4 leaves AutoNav by itself or drops the mode, and when `vehicle_status` is > 2 s old. It sends no disarm command, so it cannot hit a pilot who
  has just taken Manual. ⚠️ Needs BOTH `disarm_guard.enabled` + `position_wait.enabled` here and `COM_OBL_RC_ACT` = 7 on the FC (0 in the 09-14 backup;
  set to 7 by the operator 12-25, read back). Not 5 (Hold): indoors that falls to Land, 3.1 s instead of 1.1 s (simulator). Undo the program: `~/deploy_backup_20261225/autonav_mode_before_guard/`. Never on a drone: it would disarm in the air. ⚠️ Residual: only the speed messages lost while the heartbeat arrives.
  - **Simulator (`~/sim`, README there; scripts `src/autonav_mode/test/sitl`), PX4 a52c38b07d unchanged, last drive command or beat → motors off:** program frozen,
    killed, link dead, link away 3 s, mode dropped by PX4, transmitter lost, GPS or odometry lost: 1.0-1.1 s (today's version 3.3-3.4 s; position
    lost: zero at once, disarm 1.1 s instead of 2.0 s later). 0.5 s pause: drives on. Manual before or after a freeze: stays armed. Restart of the program: stays disarmed.
    ⬜ Not shown: real serial link, wheels, stopping distance → stand test.
    Run at most 2-3 cases at once: short of CPU the simulated sensors stop (`No valid data from Baro`), the position is really lost and the guard rightly disarms.
  - **Codex 2nd look 12-25 (`codex/20261225_151217.md`): GO for wheels off the ground, NO-GO for driving.** ⚠️ AutoNav needs `rover-ekf-bridge`, which is for the FLOOR only
    ⇒ first real test = on the floor, STANDING STILL: armed in AutoNav, no goal, no `/cmd_vel` (speed zero), then freeze the program → PX4 must disarm in ~1.1 s.
- 🔴 **Manual, transmitter signal lost (simulator 12-25, today's settings, no position):** `NAV_RCL_ACT` = 1 → Hold refused → Land: the last throttle stays on, motors
  off after ~2.3 s (`COM_DISARM_LAND`). The kill ch12 cannot reach the FC then. On the real rover it also depends on what the receiver sends on signal loss, ⬜ not tested.
- **Both default OFF.** The map-frame stack must run with them ON: `autonav_mode/config/map_nav.yaml`, not loaded
  by the `rover-autonav-mode` service yet. Deploying it is the operator's go.
- ⛔ Never `colcon build` `autonav_mode` in `~/ros2_ws` to try something: the live service runs that very file.
  Build with `--build-base`/`--install-base` elsewhere.

**Deploy prerequisites, in order:**
1. A map, with localisation that passes (`tools/map_eval.sh`, §E1b).
2. Operator go: the manager, map-frame Nav2 (`nav2_map_nav.launch.py`), and the permit ON.
3. The **AutoNav stop test** (G-Control manual PXL-GC-UM-001 §2.5; formerly "throttle-drop test"),
   wheels off the ground:
   - a) RC → Manual · b) RC → Hold (outdoors with GPS only, see the Hold line above) · c) manager frozen (`kill -STOP`, needs the permit) · d) disarm ·
     e) `nav-stop` · f) Nav2 frozen (`controller_server`, stop ≤ 0.5 s through the `/cmd_vel` watchdog).
   - Run `python3 tools/autonav_stop_test.py` on the companion throughout. It is read-only and
     timestamps the trigger, PX4 `rover_throttle_setpoint` → 0 and all-wheels-stopped, and flags HELD
     = FAIL.
   - Wheels off the ground, wheel RPM is a valid stop ruler; on the floor it is not (use tape or `/scan`).
4. Outdoor safety tests.

**Tests (offline, domain 42):**
- `test/test_core.py`, `test/test_localisation.py`, `test/test_nogo.py`, `test/test_position.py`: 121 tests. `autonav_mode`: gtests for the permit and the wait.
- `test/offline/safety_test.py`: the real manager against injected faults (jumps, disagreeing matches, restarts,
  silence, wrong map, permit off, late, ignored or foreign Nav2 goals, Nav2 gone). Run part `1` (~2.5 min) and `2` (~1 min); on the companion one at a time with `nice` (video), and not beside `tools/test_loc_service.sh`. 12-25: part 1 crashed since the `odometry_reset` rule, because it moved the rover in one step; it now moves at 2 m/s.
- `test/offline/nogo_test.py [map dir]`: the REAL Nav2 on a real map with its zones, and a simulated drive; ~1 min.
- `test/offline/integ_test.sh`: real Nav2 on house_map_v4 + `fake_px4.py`. All of them exit non-zero on failure.
- ⚠️ Not covered offline: the wheels themselves. That is the stop test above.
- ✅ **Stop test part A, DISARMED on the stand, 12-25 13:47** (`tools/autonav_stop_disarmed.py`, the real `autonav_mode` and FC): speed
  output to zero after: permit stops 0.29 s · permit withdrawn 0.00 s · sender frozen 0.25 s · `/cmd_vel` stops 0.45 s (3 × each) ·
  bridge ends (position lost, eph 14 m) 0.55 s. It says nothing about the wheels: part B (armed: RC → Manual, Hold, disarm,
  kill ch12) is still to do.
- 🔴 **Found on the way: `/odom` did not reach other programs on the companion** (0 messages over shared memory, 232 in 5 s over UDP), so
  `rover_ekf_bridge` got nothing and AutoNav would have been refused. Cause: `RemoveIPC=yes` (systemd-logind default) and no linger for
  `roz`: when the last login ends (10:09:52 and 10:18:21 that day; every G-Control command is a login), logind deletes `/dev/shm/fastrtps_*`
  of the running services. Seen as `(deleted)` in `/proc/<pid>/maps`. ✅ Fixed 12-25 13:50 (operator's go): `loginctl enable-linger` as `roz`
  (no sudo needed), then the three services restarted: 329 `/odom` messages in 6 s over shared memory. ROZ-NAV2 has linger already. ⬜ Look
  again after the next power-on: `loginctl show-user roz -p Linger`, and `/odom` with a local subscriber.
- `test/offline/cli_test.sh`: through `rover-map`. ⚠️ It writes then deletes `house_map_v4` places and
  missions on ROZ-NAV2.

## C7. `rc_control_node`

Watches RC channels for operator actions — FPV camera switch and shutdown. Parameters:
`channel_index`, `tolerance`, `hold_time`.

## C8. `microxrce-agent` / `mavlink.router`

```
MicroXRCEAgent serial --dev /dev/ttyAMA4 -b 921600
mavlink-routerd                      # config in /etc/mavlink-router/
```

MAVLink reaches the companion at **`tcp:127.0.0.1:5760`** — this is what `tools/set_param.py` uses.

> ⛔ Never infer radio health from MAVLink rates at `tcp:5760` — that measures the whole chain, not
> the link.

## C9. Built but idle

`obstacle_distance`, `rov_collision_stop`, `collision_manual_mode`, `optical_flow` — superseded by
the Gemini. No units, no live nodes. Slated for deletion.

---

## C10. PX4 external modes (px4_ros2) — how they work, how to add one, how they fail

AutoNav is not a PX4 flight mode. It is an **external mode**: a ROS 2 process that registers itself
with the flight controller at runtime and then supplies setpoints. Understanding the handshake
matters, because most of the ways it "breaks" are the handshake behaving exactly as designed.

### C10.1 The registration handshake

```
companion                                   flight controller
─────────                                   ─────────────────
NodeWithMode<AutoNavMode> starts
ModeBase(node, "AutoNav")
  └── RegisterExtComponentRequest   ──────▶  name, register_arming_check,
      (/fmu/in/…)                            register_mode, register_mode_executor
                                  ◀──────  RegisterExtComponentReply
                                             success · px4_ros2_api_version
                                             mode_id · arming_check_id
if !success                → throw, exit 250
if api_version mismatch    → throw, exit 250
if no reply before timeout → "timeout while registering external component"

then, continuously:
                                  ◀──────  arming check requests
  arming check replies            ──────▶
```

**Both halves must keep running.** After a successful registration the FC keeps polling the mode's
arming check; if those requests stop arriving the library throws
`"Timeout, no request received from FMU, exiting (this can happen on FMU reboots)"` and the process
exits with status 250. `Restart=always` then restarts it. **That exit is the library working
correctly**, not a crash in our code.

### C10.2 Mode ID → `nav_state`, and how to select the mode

The FC assigns a `mode_id` **at registration time**. External modes are selected over MAVLink /
`VehicleCommand` with `DO_SET_MODE`:

| `param1` | `param2` (main) | `param3` (sub) | Selects |
|---|---|---|---|
| 1 | 4 | **11** | EXTERNAL1 ← **AutoNav lives here**, `nav_state 23` |
| 1 | 4 | 12 … 18 | EXTERNAL2 … EXTERNAL8 |
| 1 | 4 | 3 | Hold |
| 1 | 1 | 0 | Manual |

```bash
# verified 2026-08-09: AutoNav is EXTERNAL1
ros2 topic echo /fmu/out/vehicle_status_v1 --once | grep -E "nav_state|arming_state"
```

⚠️ `param1 = 1` means "custom mode"; it is **not** optional. `from_external = true` and
`target_system = target_component = 1` are required — see `tools/l2_test.py::send_cmd`.

### C10.3 🔴 MODE REQUIREMENTS — the part that catches everyone

**A mode's requirements are not declared by the mode. They are derived from its setpoint type.**

`AutoNavMode` constructs a `RoverSpeedRateSetpointType`, whose `getConfiguration()` returns:

```cpp
config.control_allocation_enabled = true;
config.rates_enabled              = true;
config.attitude_enabled           = false;
config.velocity_enabled           = true;    // ← THIS creates the requirement
config.position_enabled           = false;
```

`velocity_enabled = true` means **PX4 requires a valid local velocity estimate** to run the mode.

> 🔑 **PX4 RELAXES MODE REQUIREMENTS WHILE DISARMED AND ENFORCES THEM WHILE ARMED.**
>
> This single fact produces the most confusing symptom in the system. Measured 2026-08-09:
>
> | | `DO_SET_MODE 4/11` | result |
> |---|---|---|
> | **disarmed** | accepted | `nav_state 23`, holds ≥20 s |
> | **armed** | **refused** | `nav_state` stays 0 — **as does every other mode, including Hold** |
>
> It presents as "the external mode is broken". It is not. It is the estimate requirement being
> enforced. QGroundControl shows it as a **navigation error**.

**Where the velocity estimate comes from indoors:** nowhere, unless **`rover-ekf-bridge`** is
sending (since 2026-12-26: only after the floor confirmation, see below). There is no GPS indoors, and the bridge is the only external-vision velocity source.

```bash
# the check that tells you which situation you are in
ros2 topic echo /fmu/out/failsafe_flags --once | grep -E "local_velocity_invalid|local_position_invalid"
#   local_velocity_invalid: true   → AutoNav will be refused while armed
#   local_velocity_invalid: false  → good to arm
```

**Measured 2026-08-09/10:** bridge stopped → `local_velocity_invalid: true`, mode refused armed.
Bridge started → `false` within seconds → AutoNav engaged, held, drove, and S1 passed. The 2026-07-22
floor test recorded the same thing: *"rover-ekf-bridge started → v_xy_valid true → AutoNav arms."*

> ✅ **INSTALLED 2026-12-26 00:23, both Pis:** the bridge starts at boot but sends **nothing** until
> the operator confirms in G-Control that Terra stands on the floor (`rover-map nav-floor`), per loaded goal, disarmed, with a
> valid map position. `nav-status` → `bridge` = `off` / `getting_ready` / `ready_to_arm` / `in_use` + reason. It ends 60 s after a disarm,
> on a cancel while disarmed, or unused for 10 min. Wheels that swing, slip against the map or stop reporting, or a dead bridge
> program, disarm the rover (~2 s in the simulator). Look: `ros2 topic echo /rover_ekf_bridge/state`. Rules: `rover_ekf_bridge/gate.hpp`,
> `rover_nav_manager/bridge.py`; tests: `autonav_mode/test/sitl/bridge_test.py`. Nobody starts it by hand any more.
>
> **Measured on Terra 2026-12-26:** disarmed floor test passed (`ready_to_arm` 1 s after the word; uncertainty 0.71 m after 3 min standing, starts low again at
> the next word; silent at once after a cancel). Armed 25 s in AutoNav without Start: wheels 0 rpm. ⛔ **Not shown: anything while driving.**
>
> ⛔ **NO SELF-DRIVEN GOAL HAS BEEN DRIVEN YET, although G-Control may offer Start.** Codex: install GO, stop drives and 1 m goal NO GO until the checks in section 5 of
> `~/pxlabs_docs/codex/20261226_123150.md` pass. **INSTALLED on both Pis 2026-12-26 12:45** (`9b3d741`, undo tag `before-speed-guard`), simulator runs passed: Start only when PX4
> really uses the wheel speed (`wheel_speed_not_used`, `bridge_not_running`); `speed_guard.hpp` (overspeed, rolling back, not stopping → zero speed, then disarm); no backwards
> command; 0.15 m/s for the first drives; `nav-status` → `last_fault`, and a new floor confirmation after every safety stop.
> **Next, the operator starts each drive:** armed in AutoNav without Start, then stop drives of about 0.3 m (kill switch, RC to Manual, Stop in G-Control; each ≤ 1.0 s and
> ≤ 0.30 m), then 1 m, then 2 m. Keep G-Control's Radio page closed: during RC calibration PX4 ignores the sticks and the kill switch.
> **ESC time-out** (300 ms, 2 A on all four, read 2026-12-26): not proven by a test. The operator decided against a CAN interruption test; the ESCs are watched over
> CAN (`/fmu/out/esc_status`). ⚠️ None of our programs reports ONE missing ESC while its partner on that side still answers; both of a side silent → disarm within 4 s (simulator).
> **ESC motor current limit** `l_current_max` 25 → 30 A on all four, 2026-12-26 14:53; not driven yet with it.

⛔ **Start the bridge on the FLOOR only.** Wheels-up + bridge + closed loop is a self-sustaining
limit cycle that only a disarm stops. The floor confirmation in G-Control is that rule now: **never confirm it on the stands.**

### C10.4 Mode lifecycle hooks

| Hook | When | AutoNav's use |
|---|---|---|
| constructor | process start | create the setpoint type, declare params, subscribe `/cmd_vel` and `/scan` |
| `onActivate()` | mode entered | hold zero until a `/cmd_vel` arrives |
| `updateSetpoint(dt)` | every control cycle while active | apply the collision reflex, then publish speed + yaw rate |
| `onDeactivate()` | mode left | stop |
| arming check | continuously, FC-driven | reports whether the mode is safe to arm into |

The reflex lives inside `updateSetpoint`, at the single funnel to the motors — so **nothing that
commands `/cmd_vel` can bypass it**, whether that is a test script, Nav2 or a joystick.

### C10.5 Adding a new external mode

1. Subclass `px4_ros2::ModeBase`, give it a unique name string.
2. Choose a setpoint type — **this determines the mode requirements** (C10.3). Pick the weakest one that
   does the job; every capability you enable adds an estimator requirement that must be satisfiable
   in your environment.
3. Implement `updateSetpoint()`, and `onActivate()`/`onDeactivate()` if state must be reset.
4. Wrap with `px4_ros2::NodeWithMode<YourMode>` in a `main.cpp`.
5. Add a systemd unit with `Restart=always` — the process legitimately exits on FC reboot.
6. It will land in the **next free EXTERNAL slot**. Do not hard-code sub=11 without checking; sweep
   11–18 and read `nav_state` back.
7. Verify: registration in the journal, `nav_state` reachable **disarmed**, then `failsafe_flags`
   clear, then armed.

### C10.6 Failure modes and their signatures

| Symptom | Cause | Action |
|---|---|---|
| `nav_state` stays 0 **armed**, works disarmed | mode requirement unmet — almost always `local_velocity_invalid` | load a goal, confirm the floor in G-Control, wait for `ready_to_arm` (C10.3) |
| `Timeout, no request received from FMU` → exit 250 | FC stopped polling the arming check; normal on FC reboot | systemd restarts it; check it settles |
| Restart every ~12 s, forever | **TRAP 1c** — the FC is holding a stale external-mode slot. A stop-and-wait does **not** clear it | **stop the service, reboot the FC, then start the service** — in that order |
| `Registration failed` / api version mismatch | `px4-ros2-interface-lib` and PX4 firmware out of step | match the lib branch to the firmware |
| Mode enters but nothing moves | the reflex is blocking forward, or no `/cmd_vel` | `journalctl -u rover-autonav-mode | grep collision-diag` |

> ⚠️ **`NRestarts` is cumulative since boot, not a rate.** On 2026-08-09 a count of 22 was read as an
> active crash loop; the service in fact had 20 minutes of uptime and the real cause was C10.3. Check
> the restart *timestamps* before concluding anything from the count.

# Part D — Bring-up and verification

## D1. Cold start

Services are `enabled` and start at boot. After boot, wait ~60 s, then:

```bash
systemctl is-active rover-camera rover-scan rover-odometry rover-autonav-mode \
                    rc_control_node microxrce-agent mavlink.router
```

## D2. Gemini (`rover-camera`) — ALWAYS verify, never trust `is-active`

```bash
python3 ~/ros2_ws/tools/camera_restart_check.py            # right after a restart
python3 ~/ros2_ws/tools/camera_restart_check.py --since=-120min --secs=15
```

Checks the unit, that **both** depth and colour streams actually started, live rates, depth↔colour
alignment, and unaligned-depth warnings.

> 🔴 **A restart can come up half-dead** — unit active, parameters answering, **depth and colour
> never started, nothing logged**. A second restart clears it.
> ⚠️ The stream-start check greps a **3-minute** journal window; outside it, it false-fails. **Trust
> the rates.** Use `--since=-120min` (equals form; `--since -120min` fails to parse).

Expected healthy: depth ~28–30 Hz, colour ~18–21 Hz at 30 fps configured.

## D3. Odometry and TF

```bash
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link camera_link
journalctl -u rover-odometry -n 20 | grep "heading source"
```

## D4. Flight controller link

```bash
python3 ~/ros2_ws/tools/set_param.py RO_YAW_RATE_P     # should read 0.08
ros2 topic hz /fmu/out/esc_status
```

## D5. Before any armed test

1. `vcgencmd get_throttled` → `0x0`
2. Gemini verified (D2)
3. FC parameters re-read (A4) — they do not survive every reboot
4. `ps -eo pid,pcpu --sort=-pcpu` → nothing unexpected eating a core
5. 🔴 **S1 kill-switch test in AutoNav — see the conflict in D6 before relying on it**

## D6. Arming into AutoNav

**AutoNav is a custom `px4_ros2` external mode (nav_state 23) and CANNOT be armed directly via RC.**
Flipping the RC arm switch (ch5) arms into whatever the RC *mode* switch (ch6) asserts — which is
**Manual (nav_state 0)** — because an external mode has no RC switch slot. Arming "into AutoNav" from
RC therefore always lands in Manual, and a correctly-written test refuses to drive.

**Working path — arm in Manual, then software-switch:**

1. Operator arms via RC (ch5) with **throttle neutral** → armed in **Manual**.
2. Companion sends `DO_SET_MODE main=4 sub=11` → **AutoNav**. It takes and holds; the RC mode switch
   does not yank it back (verified with a 2 s hold check).
3. `onActivate` holds zero output until `/cmd_vel` arrives.

`tools/l2_test.py` implements this. It tolerates an already-armed-in-Manual start (wheels must be
stopped), skips the RC-arm wait, sends AutoNav and verifies it holds before moving. It **never
software-arms — the operator is always the arming authority.** The operator cannot see the script's
live stdout, so "arm on cue" is unreliable; **arm first** is the intended flow.

### Safety interlocks

- ⛔ **Never arm AutoNav on stands with the EKF bridge running.** Wheels-up + bridge + closed loop is
  a self-sustaining front/back limit cycle that only a disarm stops. Validate the brake **passively**
  on stands (diagnostic + `/scan`); arm only on the **floor**, where odometry is real.
- The RC **kill (ch8)** is the final authority.

> ✅ **RESOLVED 2026-08-09 — the kill switch PASSED on 2026-07-22.** The L2 floor-test record has
> *"kill switch (ch8) works ARMED inside AutoNav — now confirmed live"*, and independently, during
> a software-armed run the same day the rover drove at a wall and the operator *"stopped it with
> the KILL switch (ch8) before impact"*. `autonomy_plan.md`'s "S1 untested" was the stale record.
>
> 🔴 **BUT THE PROCEDURE ABOVE IS INCOMPLETE WITHOUT THIS PRECONDITION.**
> AutoNav uses `RoverSpeedRateSetpointType` (`velocity_enabled = true`), so PX4 requires a valid
> local **velocity** estimate. Indoors the only source is **`rover-ekf-bridge`**. The July run
> records *"rover-ekf-bridge started → v_xy_valid true → AutoNav arms"*, and *"bridge stopped
> after → safe"*.
>
> With the bridge stopped, `failsafe_flags` reads `local_velocity_invalid: true` and **the mode
> switch is refused while armed** — measured 2026-08-09: disarmed `DO_SET_MODE 4/11` → nav_state
> 23 and holds ≥20 s; armed → refused, as is every other mode including Hold. PX4 relaxes mode
> requirements when disarmed and enforces them when armed, so this looks like a broken mode and
> is not one.
>
> **Step 0 of the procedure above: load a goal, confirm the floor in G-Control, wait for `ready_to_arm`** (until 2026-12-25: start `rover-ekf-bridge` by hand).
> ⛔ **ON THE FLOOR ONLY.** The limit-cycle hazard is wheels-UP: bridge + closed loop + wheels off
> the ground is self-sustaining and only a disarm stops it.

---

# Part E — Routine operations

## E1. Recording a mapping bag

```bash
# 1. pin the Gemini to 15/15 (SD write ceiling)
sudo tee /etc/systemd/system/rover-camera.service.d/20-mapping-fps.conf   # ExecStart with 15/15
sudo systemctl daemon-reload && sudo systemctl restart rover-camera
python3 ~/ros2_ws/tools/camera_restart_check.py          # verify, expect a half-dead retry

# 2. record
ros2 bag record -o ~/map_run_$(date +%Y%m%d_%H%M%S) \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /scan /tf /tf_static /odom /camera/gyro/sample

# 3. afterwards: delete the drop-in, daemon-reload, restart, verify 30/30
```

⛔ **Also record `/fmu/out/esc_status`** — without it odometry can only be rescaled after the fact,
never recomputed. (Learned the hard way; not yet in the command above by default.)

## E1b. Mapping bag WITH THE D500 LIDAR (2026-12-23) — operator drives, Claude records

Why (operator decision 12-22/23: a FRESH map, with the lidar): `house_map_v4.db` holds no scans —
it predates the D500 — so it cannot use the 360° scan for ICP verification (`rtabmap_lidar.yaml`).
⚠️ Corrected 12-23: visual localization on v4 is NOT dead. The long-standing "0 accepted" came from
counting only the WARN-logged rejections (accepted closures are not logged); RTAB-Map's own `/info`
shows 508/541 frames accepted on the map's own bag, accurate to ~5 mm at first, then an unexplained
steady 0.4–1 m offset. Judge any map ONLY with `tools/reloc_check.sh`. Memory `indoor_mapping_slam` §18.

The Gemini and the D500 live on **ROZ-NAV2**, so the bag is recorded THERE (35 GB free on 12-23):
```bash
# on ROZ-NAV2, after an explicit GO from the operator (memory: notify_before_recording)
~/ros2_ws/tools/field_record.sh start map_house --images   # colour JPEG + raw depth + /scan_lidar
~/ros2_ws/tools/field_record.sh status                     # every MUST topic OK, size growing
~/ros2_ws/tools/field_record.sh stop
```
- **~1 GB/min** (raw colour would be ~2 GB/min) ⇒ keep the drive **≤ 15 min**.
- **Drive in Manual, by RC, kill switch = ch12.** Slow (≲ 0.3 m/s) and smooth — motion blur is what
  starves the features. Turn on gentle arcs rather than skid turns.
- In each room: a slow lap along the walls, a 2 s pause facing each wall.
- **End where you started**, facing the same way: that closes the loop.
- Then a **separate short bag** (`start reloc_test --images`, 2–3 min) starting from a DIFFERENT spot
  and heading. ⛔ The mapping bag itself is not an honest relocalization test (§17-18).

Offline afterwards (domain 42, nothing on the rover moves):
```bash
tools/lidar_map_build.sh <map bag dir> ~/rover_data/maps/house_map_v6.db     # replays at 0.3x
tools/reloc_check.sh ~/rover_data/maps/house_map_v6.db <reloc_test bag dir>   # counts ACCEPTED
```
`reloc_check.sh` counts acceptances from RTAB-Map's own `/info`, never from `map→odom` moving.

To compare relocalization setups in one go (2026-12-24, on ROZ-NAV2 where the bags are, rover idle):
```bash
tools/map_eval.sh ~/rover_data/maps/house_map_v6.db <reloc_test bag dir> --self <map bag dir>
#   variants vis (Gemini only) · icp (Gemini + D500 ICP) · visicp (Reg/Strategy 2) = THE LIVE SETUP; one table at the end
#   add --legacy-crop for maps built before 2026-12-24 (35 % image crop: house_map_v4, Indoor_House)
```
- Columns: fixes and fix ratio, time to the first fix, longest gap, and **jumps** (each fix vs the
  previous one carried by odometry: the ruler a relocalization bag has with no ground truth).
- With `--self`: accuracy vs the map's **optimised** poses (`rtabmap-export`, never `Node.pose`).
- **Agreement** between variants: Gemini-only and ICP use different sensors, so close agreement is
  evidence both are right.
- 🔄 **Eased 12-25 at the operator's request: ≥ 0.80 instead of ≥ 0.95, AND the live rules never lose the position on the
  way** (`position_lost`; for example no match for > 5 s, where the rover would stop). No standard gives a percentage (ISO 18646-2 describes
  tests, and is not for safety). Reference: Labbé & Michaud 2022, RTAB-Map in a flat at changing light: 58-89 % of pictures on
  a one-drive map, 87-94 % on two merged ones (classic features). Code: `map_job.py why()`, `loc_auto.py`, `rover_map.py`.
- **PASS RULE lines (operator, 12-24; the number is now 0.80):** on visicp, EVERY relocalization bag has matched / total ≥ 0.95 after the
  first fix with ≥ 100 frames after it. No fix = fail; the map's own bag never counts. ⚠️ It counts ACCEPTED
  matches; the same line shows where the live rules would have seen the position jump.
- `inputs.sha256` in the result folder records which map and settings files were judged.
- Runtime ≈ (reloc bag + map bag) × number of variants, plus ~35 s per run.

## E2. Replay-mapping

```bash
export ROS_DOMAIN_ID=42        # MANDATORY — the live stack is on domain 0
ros2 run rtabmap_slam rtabmap --ros-args \
  --params-file src/rover_nav2/config/rtabmap_mapping.yaml \
  -p database_path:=/home/roz/house_map_vN.db \
  -r rgb/image:=/camera/color/image_raw \
  -r depth/image:=/camera/depth/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info
ros2 bag play <bag> --clock --rate 0.3
```

> 🔴 **Shut it down by signalling the rtabmap BINARY, not the `ros2 run` wrapper.** SIGINT to the
> wrapper never reaches the child, and the database closes with `0 words / Optimized graph: 0 poses`
> — the whole graph lost. Find it with `pgrep -f /opt/ros/jazzy/lib/rtabmap_slam/rtabmap`, allow
> ~90 s to drain first, and confirm `Saving database ... done!` in the log.

## E2b. Verifying a map — MANUAL, BY THE OPERATOR

**Do this before localizing in a new map.** A map can be internally consistent, score well on every
statistic, and still be a picture of nowhere. The only person who can say whether it is the actual
room is the person who drove it.

```bash
python3 ~/ros2_ws/tools/map_review.py ~/house_map_vN.db
# writes <name>_review.png, <name>_plan.png and the exported cloud beside the database
```

The tool exports the cloud and the keyframe poses, **removes the rover's own body**, and renders
three views plus a plan view with the map axes and the driven path.

> **Why the rover body is stripped.** The mask that crops the plate out of each depth frame is
> discarded whenever the cropped height does not divide exactly by `Grid/DepthDecimation`
> (`autonav_reference.md` §9). In `house_map_v4` that was **31,299 of 266,053 points — 11.8% of the
> cloud**: the plate drawn at *every position the rover occupied*, so the map showed **a trail
> through the floor tracing exactly where the vehicle drove.** That is what makes a perfectly good
> map look broken. `--keep-rover` shows the contamination if you want to inspect it.
>
> **Recognising it without the tool:**
> - **Visually** — a band of clutter following the driven path, thickest where the rover lingered.
> - **In the log** — `util3d.cpp:1251 ... Cannot apply ROI ratios ... Ignoring ROI ratios`, **once
>   per frame** (740 times in one 488 s replay). If you see that during a mapping run, **the map you
>   are building contains the rover.**

### The five questions — put these to the operator

| | Question | What the answer means |
|---|---|---|
| **Q1** | **Any wall drawn twice?** Two parallel lines a few cm apart in the plan view, or a corridor at two slightly different angles. | **The one that decides it.** Doubling is the drift signature. In `house_map_v3` every wall was multiplied — the cause was a 19% odometry over-report, not heading. None ⇒ the geometry is sound. |
| **Q2** | Is the shape the room? Proportions, doorways, where corners fall. | Wrong shape ⇒ the map is not of this place; stop and rebuild. |
| **Q3** | Recognisable objects in true colour, in the right places *relative to each other*? | Confirms the map is metrically sound, not merely self-consistent. |
| **Q4** | Anything **missing** that was driven past? | A coverage gap, **not** a geometry error — different problem, different fix (drive it again). |
| **Q5** | Is the floor flat? Orbit to eye level and sight along it. | A sloping or bending floor is accumulated **pitch** error. The wall-calibration rig only ever checks yaw, so nothing else catches this. |

### Reading the numbers the tool prints

- **`room` vs `driven`** — the grid always extends beyond where the rover went, because the Gemini
  sees ~4 m ahead. Those outer regions were observed at distance and never approached, so they are
  the least accurate part of the map. In v4: a 2.98 × 3.92 m room from a 1.92 × 1.69 m driven area.
- **Rover body percentage** — should be near zero once `Grid/DepthDecimation` is right. A large
  number means the ROI mask is being discarded again.

⚠️ **Glossy dark surfaces map badly** and this is expected, not a failure of the run: a blue steel
almirah came out ~1.5× thicker than matte walls and closer than it really is. The error is toward the
rover, so it **fails safe** for navigation. Do not "fix" it by deleting points from the cloud — that
changes the picture, not the map.

## E3. Localizing

```bash
ros2 run rtabmap_slam rtabmap --ros-args \
  --params-file src/rover_nav2/config/rtabmap_localization.yaml \
  -r rgb/image:=/camera/color/image_raw \
  -r depth/image:=/camera/depth/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info
```

Success is `map→odom` **changing**, not merely existing — it is restored from the database at
startup. Watch `ros2 run tf2_ros tf2_echo map odom`.

## E4. Measuring anything

```bash
ps -eo pid,pcpu --sort=-pcpu | head        # ALWAYS first
bash ~/ros2_ws/tools/cpu_catcher.sh        # traps short-lived CPU spikes
python3 ~/ros2_ws/tools/wall_probe.py      # absolute reference: wall distance ±1 mm, bearing ±0.26°
```

> 🔑 **Start the measurement, then go quiet.** Issuing commands during a perception measurement
> starves the Gemini and produces confident wrong answers.

## E4b. Anything long-running goes in tmux

The link to this box drops — WFB fades, the relay tunnel restarts — and a bare SSH shell takes its
work down with it. A bag recording, a replay-map, a floor test or a long measurement must not be
the thing that dies.

```bash
tmux new -As rover      # attach to "rover", create it if absent
# ...start the long job, then let the link do whatever it likes...
tmux attach -t rover    # after reconnecting
```

`tmux`, `screen` and `byobu` are all installed. `~/.tmux.conf` (2026-09-04) sets 50 000 lines of
scrollback — after an outage that scrollback is the only record of what happened while you were
gone — plus mouse scrolling and `aggressive-resize`, so reattaching from a different-sized terminal
(the laptop at the rover instead of the GCS) does not letterbox the pane.

⚠️ **Shift-drag to select** if you want the terminal's own copy/paste; mouse mode takes the
plain drag.

Since 2026-09-04 sshd also probes for dead peers — `ClientAliveInterval 30`,
`ClientAliveCountMax 4` in `/etc/ssh/sshd_config.d/60-keepalive.conf` — so a session whose link
died is reaped in ~2 minutes instead of parking until TCP gives up. 🔑 **That reaps the SESSION,
not the WORK: it makes tmux more necessary, not less.** The probes are encrypted and in-channel,
unlike `TCPKeepAlive`, so they also stop an idle connection from being timed out by the relay.

## E5. Recovery

| Symptom | Action |
|---|---|
| No MAVLink | check `ttyAMA0`, the PX4 MAVLink instance, `mavlink.router` |
| No DDS topics | `microxrce-agent`, `ttyAMA4`, the XRCE parameter on the FC |
| No `/scan` or no cloud | **half-dead Gemini first** (D2) |
| Localization degrading | **measure the colour rate**, then restart the Gemini (`rover-camera`) |
| Service latched `failed` | `sudo systemctl reset-failed <unit>` |
| No video | CPU-starvation latch first — a restart alone does not clear it |

⚠️ Remote recovery path is **WFB → relay `:2222` → companion `:22`.** There is still no onboard
**Wi-Fi** fallback — `wlan0` is off at the device-tree level. The wired path below is the only
other way in.

## E5b. Wired fallback — when WFB *and* the Wi-Fi uplink are both down

Added 2026-09-03. Config: `/etc/netplan/60-eth0-recovery.yaml` (+ a `RequiredForOnline=no`
drop-in in `/etc/systemd/network/10-netplan-eth0.network.d/`). `eth0` is `optional`, so an
unplugged cable never delays boot, and its DHCP route metric is **300** — it can never outrank
the Wi-Fi uplink's metric 50 while that uplink is alive.

Plug a cable into the Pi's Ethernet port. Three ways in, in order of what the far end offers:

| Far end | Companion gets | How you connect |
|---|---|---|
| Router / phone tether / laptop sharing | DHCP lease, route metric 300 | whatever the router hands out |
| Laptop set to "automatic" (no DHCP server) | `169.254.x.x` link-local | `ssh roz@Vind-Roz.local` — avahi/mDNS, **zero config both ends** |
| Laptop set to static `10.10.10.20/24` | `10.10.10.10/24`, always | `ssh roz@10.10.10.10` — no name resolution needed |

`10.10.10.10` is deliberately trivial to remember under pressure — the laptop side is
`10.10.10.20`. It collides with nothing in use: `192.168.1.0/24` = LAN uplink, `10.5.5.0/24` =
WFB/relay tunnel, `10.5.7.0/24` = relay cluster plan — and it leaves `10.41.10.0/24`, the PX4
ethernet default, free for a future wired FC link instead of spending it here.

⚠️ The address only appears **once carrier is present** — `ip -br addr show eth0` reading empty
with no cable in is correct, not a fault. Verify after plugging in with
`networkctl status eth0` (expect `State: routable`), not with `is-active`.

---

# Part F — Not yet written

Stubs, in the order they will likely be needed:

- **F1 — Map creation, end to end.** ✅ *Partly written:* E1 records the bag, E2 replay-maps,
  **E2b verifies the result with the operator**. Still missing: the **drive pattern** as a procedure
  (station spacing, how much rotation at each, how to close the loop) and **quantitative acceptance
  criteria** to sit alongside E2b's five questions.
- **F2 — Map export and QGC integration.** Getting an occupancy grid into QGroundControl, frame and
  origin conventions, how the operator picks a goal on it.
- **F3 — Mission definition and execution.** How a patrol route is expressed, stored and run; what
  AutoNav consumes; abort and resume behaviour.
- **F4 — Nav2 configuration.** Costmap layers, footprint, inflation, and **the recovery behaviours
  that must stay deleted** (`autonav_reference.md` §11).
- **F5 — Outdoor bring-up.** DroneCAN GPS, STL-19 re-integration (lidar then owns `/scan`, depth
  remaps to `/scan_depth`), GPS waypoint missions.
- **F6 — Drone configuration.** The same FC on the aerial airframe: which parameters differ, and the
  revert checklist.
