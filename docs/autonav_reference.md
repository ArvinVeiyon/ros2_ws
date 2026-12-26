# Vind-Roz AutoNav — Technical Reference

> **Rev. 2026-08-09.** The stable engineering reference for autonomous navigation on the Vind-Roz
> rover: what it is meant to do, what it physically is, which numbers are measured and trustworthy,
> and which constraints cannot be designed around. Written to be cited by section, not read once.
>
> Companion to `docs/autonomy_plan.md` (modes and tests), `docs/rover_geometry.md` (the authority on
> every dimension) and `docs/rover_yaw_response.md` (the authority on yaw).
>
> **Every number marked measured has a method recorded alongside it. Treat anything without one as
> an assumption awaiting a test.**

| § | Section |
|---|---|
| [1](#1-goal-and-scope) | Goal and scope |
| [2](#2-the-four-questions) | The four questions |
| [3](#3-platform-inventory) | Platform inventory |
| [4](#4-geometry-and-frames) | Geometry and frames |
| [5](#5-calibrated-constants) | Calibrated constants |
| [6](#6-odometry-and-heading) | Odometry and heading |
| [7](#7-motion-envelope) | Motion envelope |
| [8](#8-perception) | Perception |
| [9](#9-mapping-and-localization) | Mapping and localization |
| [10](#10-known-faults) | Known faults |
| [11](#11-inviolable-rules) | Inviolable rules |
| [12](#12-test-ladder-and-status) | Test ladder and status |
| [13](#13-fitness-assessment--dated) | **Fitness assessment — dated** |
| [14](#14-method-notes) | Method notes |

---

## 1. Goal and scope

"Autonomous" is not one capability. State **how autonomous, for which application**, before
building — the answer changes the hardware and the safety case.

### Application A — indoor surveillance · FIRST TARGET

The operator picks a room or a patrol route on a saved house map and presses go. The rover
localizes itself, routes there, avoids people and moved furniture, streams video, returns to base,
repeats.

Everything above "drive 3 m forward" in this application is a **localization** problem, not an
obstacle-avoidance one.

### Application B — outdoor GPS mission · LATER

Drive to a GPS waypoint in open ground with 360° obstacle avoidance and no operator. Blocked on
hardware (DroneCAN GPS, 360° lidar) and on Application A being proven first.

> ⚠️ **Scope boundary.** This rover shares a flight controller and a companion computer with an
> aerial drone on a different airframe. **Any FC parameter change made for the rover must be
> reverted before flight**, and is called out where it applies.

---

## 2. The four questions

Every autonomous vehicle answers four questions. Ours are in very different states, and confusing
them wastes weeks.

| # | Question | Provided by | State |
|---|---|---|---|
| **Q1** | Where am I? | Localization | ⚠️ works at mapped viewpoints; **not yet fairly measured** |
| **Q2** | What is around me? | Perception | ✅ forward sector only, permanently |
| **Q3** | How do I get there? | Planning | ⬜ configured, unproven |
| **Q4** | What if it goes wrong? | Failsafe | ⚠️ kill switch **passed 2026-07-22** (§12); reflex proven; no failsafe policy for lost localization or no-route — 🔴 **and PX4's own position-loss fallback (→ Land) may leave the rover driving, §10 (2026-12-24, untested)** |

> 🔑 Q1 has historically been treated as gating everything. It gates **mapped patrol**. It does
> **not** gate point-and-go, which needs no map and is available whenever the safety tests pass.

---

## 3. Platform inventory

| Element | Part | Notes |
|---|---|---|
| Companion | Raspberry Pi 5, BCM2712, 4-core, 8 GB | Ubuntu 24.04.1 aarch64, ROS 2 Jazzy |
| Flight controller | Custom Pixhawk 6X-RT (in-house PCB) | NXP i.MX RT1176 M7+M4, PX4 `pxlabs-v1.17.0-2.0.0` |
| IMUs | ICM-42688-P · ICM-45686 · BMI088 | three independent, ~400 Hz each |
| Magnetometer | BMM350, 50 Hz | 🔴 **suspect** — single, internal, inside a metal body |
| Depth camera | Orbbec Gemini 336L | USB3, 640×360 registered depth + colour, min range 0.308 m |
| Drive | 4× VESC over DroneCAN, skid-steer | addresses 10–13; ESCs doze at rest. **Motors: Yalu 6" hub, 24 V 250 W — DIRECT DRIVE, no gearbox.** Wheel **155 mm** measured (6" nominal runs *over* nominal). 🔑 **ADDRESS MAP, established 2026-08-13 by spinning each wheel by hand and reading which address moved: `10` = right-front · `11` = front-left · `13` = rear-left · `12` = right-rear (by elimination, NOT directly confirmed).** Sides are `L={11,13}` `R={10,12}`; **addr 10 reports INVERTED** (`SIGN={10:-1.0}`) and that was re-confirmed on 2026-08-13 — its raw integral came out negative |
| Rangefinder | TFmini, `ttyAMA2` | 0.3–12 m, **drone-bound** |
| 360° lidar | LDRobot STL-19 | ⬜ **not fitted** — allocated to the drone |

### CPU budget — the binding constraint

Four cores, and perception fills them. Measured steady state with the full stack plus localization:

```
rtabmap (localization)   ~79%      camera wrapper          ~57%
wheel_odometry           ~53%      MicroXRCE agent         ~20%
claude (tooling)       55-86%      rc_control              ~11%
```

⛔ **There is no GPU escape.** The Pi 5 has no H.264 encoder (`rpivid` is decode-only),
`h264_v4l2m2m` reports no valid device, `h264_vaapi` has no driver, `card0` is `v3d` (3D only).
Everything heavy is already multi-threaded, so more threads cannot help. The only real offload would
be a camera with onboard H.264.

---

## 4. Geometry and frames

ROS REP-103 throughout: **+x forward, +y left, +z up**. `base_link` is the skid-steer rotation
centre, on the ground plane.

| Dimension | Value | Note |
|---|---|---|
| Top plate length | **0.730 m** | the widest and longest extent — **this is the footprint** |
| Top plate width | **0.450 m** | wheels sit *inboard* of the plate |
| Ground → top plate | **0.235 m** | ⚠️ operator re-taped **0.267 m** (floor → deck top) 2026-12-18; the 12-19 camera TF uses 0.267. Reference point of the old 0.235 unknown — re-tape both before relying on either. |
| Track (hub to hub) | **0.310 m** | ⚠️ NOT the widest extent |
| Wheelbase (hub to hub) | 0.430 m | ⚠️ **never use as track** |
| Rotation centre → front plate tip | **0.345 m** | defines where `base_link` sits |
| `front_overhang` (scan origin → bumper) | **0.337 m** | ✅ measured (OLD centre mount): parked square to a wall, zero gap, 178 consecutive scans with min == max. 🔴 **STALE since the 2026-12-19 front remount** — nominal now ~0.038 m (lens x 0.331 → nudge bar x 0.369); `mode.hpp` still uses 0.337 ⇒ reflex stops ~0.30 m early. Re-measure at a TAPED distance (zero-gap no longer works: inside the 0.300 m depth min) → [`rover_geometry.md`](rover_geometry.md) §5. |
| `/scan` range scale | **0.9845** (−1.55%) | ✅ **Two-point tape calibration 2026-08-12.** Tape 1.960 m → `/scan` 1.932; tape 0.345 m → `/scan` 0.342. Fitting `scan = a·tape + b` gives **a = 0.9845, b = +2.3 mm** — i.e. a pure scale error with **no meaningful offset**. 🔑 Two consequences: **`front_overhang` 0.337 m is confirmed to within 2 mm** (a wrong overhang would appear as an offset), and `/scan` reads **short**, so the reflex triggers slightly **early** — the safe direction. Apply the 1.55% when comparing `/scan` travel against any other ruler. ✅ **RE-CONFIRMED 2026-08-13 at a THIRD range by operator tape**: parked 1.973 m from the bumper, the straight-ahead ray read **2.273 m against 2.274 predicted — 1 mm.** A rival free fit (scale 0.9573, overhang 0.377) that matched two closer points equally well was **refuted by 26 mm** at this range. Both constants stand unchanged. ⚠️ **Two traps found while measuring, both of which produced a wrong answer first:** (1) the operator taped to a **14 mm rib at the base of the wall** — but the `/scan` band sits **0.23–0.38 m above the floor** at ~1.5 m (cam_z 0.305, ±2.79°), so it ranges the **wall FACE and cannot see a skirting rib**; tape the face at ~0.30 m up. (2) **A person standing beside the rover while taping appears in the ±20° cone** — one 2° bin at +18° read 1.751 m against a 2.39 m wall and dragged the sector minimum *below* the reading from a closer position. 🔑 **Always profile range-vs-angle before trusting a sector minimum; a single anomalous bin is a body, not a wall** |
| Corridor half-width | **0.275 m** | plate half-width 0.225 + 50 mm heading margin |
| `base_link → camera_link` | **(0.331, +0.0475, 0.332) m, pitch 0.0315 rad (1.81° nose-down)** | ✅ **2026-12-19 FRONT-EDGE remount (CAMMOUNT v1.1), live `a6fe477`.** x/z from CAD + deck tape (not yet taped as built); y = left IR lens (`camera_link` = depth optical centre); pitch = camera IMU − PX4 attitude. Was (0.000, 0.000, 0.305) centred. → [`rover_geometry.md`](rover_geometry.md) §2 |
| Floor forward tilt | **+0.37°** | RANSAC plane fit |
| Camera roll residual | **1.54°** | ⚠️ **uncorrected**, from `z = +0.00638x +0.02681y −0.01203`, one location only |

🗄 **SUPERSEDED 2026-12-18 — the operator moved the camera to the front edge** (the plate filled ~35 % of the colour frame and hid ~0.85 m of floor past the bumper; outdoor hazards). The trade below is now accepted: a ~0.26 m blind strip ahead of the nudge bar, `cam_x ≠ 0`, and `front_overhang` + TF to redo. Kept as the record: **Why the camera stayed centred.** Centring puts the 0.300 m minimum-range circle 45 mm *behind* the
bumper, so there is no blind strip ahead of the vehicle. It trades a known, static, croppable object
(the rover's own plate in frame) for a genuine blind spot. Moving the camera breaks `cam_x = 0`,
`front_overhang` and the TF chain simultaneously.

> ⛔ **Never derive a dimension — look it up.** Two shipped bugs came from assumed geometry: the
> wheelbase used as the track (under-reporting every yaw rate by 28%), and a footprint built from
> the wheelbase rather than the plate. Both reached running code.

---

## 5. Calibrated constants

Every value here was measured against an external reference. **The method matters as much as the
number** — it tells you when the value stops being valid.

| Constant | Value | How it was obtained |
|---|---|---|
| `erpm_to_ms` | **0.003900** | Wall-referenced, 5 powered runs both directions, 0.146–0.364 m/s. Odometry over-reported ground distance by **18.8%** (mean 1.188, sd 0.029). Residual after correction **~2.4%**. ✅ **INDEPENDENTLY CORROBORATED 2026-08-12**: a tape across `house_map_v4` agreed on the long axis to within a few percent — **3.200 m mapped vs 3.1 m taped**, i.e. the map reads **+3.2% large**, just above the ~2.4% residual quoted here and nowhere near a gross error. The caveat *"includes mean slip — re-measure on a different floor"* stands, but the constant has now survived a ruler sharing none of its assumptions. ⚠️ Note the geometric value is 0.004633 and a 2.13 m tape drive gave 0.004463 — **both disagree with 0.003900 by ~16–19%, and the map says 0.003900 is the right one.** Do not "correct" it toward the geometric figure without repeating the map check. ✅✅ **VINDICATED 2026-08-13 — KEEP 0.003900.** The corrected slip-free constant is **0.004058**, so 0.003900 implies **4.0% slip**, which is physical; the old 0.004633 implied 18.8%, which was not. 🔴 **The ~20% crawl under-read is NOT a scale error — it is the ESC zero-dropout corrupting `∫ERPM·dt`** (§10). Scale contributes ~0. ⛔ **This closes the "calibrate `erpm_to_ms`" line of work: do not re-open it.** |
| ~~`erpm_to_ms` 0.004633~~ | **superseded 2026-08-09 · inputs REFUTED 2026-08-13** | The slip-free eRPM→*wheel rotation* figure from a hand push over 5 counted revolutions. Correct as a description of the drivetrain, **wrong for odometry**, which needs ground distance. Itself replaced an assumed-geometry value that was 12.2× too small. Full history in `config/rover_odometry.yaml`. 🔴 **BOTH INPUTS TO IT ARE NOW MEASURED WRONG** (2026-08-13): the encoder figure **103.34 → 119.58 ERPM-s/rev (+15.7%)** and the wheel **0.1524 → 0.155 m (+1.7%)**. The corrected slip-free value is **0.004072**. ⛔ **0.004633 was never a valid "geometric bound" — delete that idea wherever it appears.** The crawl scale "exceeding" it was the bound being wrong, not the measurement. |
| **`erpm_to_ms` slip-free** | **0.004058** (R=2) | 🔑 **THE DRIVETRAIN CONSTANT, 2026-08-13.** `π × 0.155 / 120`. **Six independent hand-rotation runs** across three sessions and four wheels: 103.34 · 112.80 · 133.30 · 132.86 · 114.46 · 120.71 → **pooled 119.58 ERPM-s/rev, sd 9.9%**, i.e. **R = 1.9930, within 0.35% of exactly 2**. ⚠️ **This is a SLIP-FREE constant (wheel rolling), NOT ground distance — do not compare it directly to the configured 0.003900**, which is a ground-distance constant. Doing exactly that produced a bogus "agrees to 0.4%" claim on 2026-08-13. **Together they imply 4.0% slip under power** — against the 18.8% the old wrong inputs forced, and far more physical. ⚠️ **Individual runs scatter ±10% and the error is the HUMAN REVOLUTION COUNT, not the hardware** — never trust one run. **Wheel measured 155 mm (6" nominal runs OVER nominal, it is not worn under).** |
| **R = 2** (motor revs per wheel rev) | **`si_motor_poles` is set to HALF the true pole count** | 🔴 **The rover is DIRECT-DRIVE hub motors (Yalu 6", 24 V, 250 W) — there is NO gearbox, so R must physically be 1.** It measures 2. Cause: `libcanard/canard_driver.c:494` sends `status.rpm = mc_interface_get_rpm() / (si_motor_poles/2.0)`, so **the CAN value is MOTOR RPM — pole-corrected, NOT gear-corrected.** Entering the pole-**pair** count into `si_motor_poles` (which wants the pole **count**) gives exactly 2× regardless of the motor. ⛔ **`config/rover_odometry.yaml` states the ratio is `pole_pairs × gear_ratio` — that model is WRONG**; pole pairs are already divided out in firmware. → §10 for the linked-pair hazard |
| `track_width` | 0.310 m | Tape, hub centre to hub centre |
| `deadband_erpm` | 5.0 | Standstill noise: 2930 samples per wheel, min 0, max 0 |
| Camera gyro bias | +0.72 °/s | Large but stable; re-estimated live at rest because it creeps thermally (+0.008 °/s over 3 min) |
| Camera gyro scale | 0.9996 – 1.0012 | Three full circles against a wall at 6.1, 9.3 and 19.5 °/s. **Not rate-dependent.** |
| Camera clock rate | +0.0022% of ROS time | 0.008° per revolution. ⚠️ gyro stamps are **device uptime**, not ROS time |
| Colour ↔ depth sync | 0.3 ms | From a recorded bag |

### PX4 rover parameters

```
READ OFF THE FC 2026-09-19:
RO_YAW_RATE_P     0.08        RO_MAX_THR_SPEED   4.93   m/s   <- was 0.6 until G2 (09-13)
RO_YAW_RATE_I     0.0         RO_YAW_P           2.0
RO_YAW_RATE_CORR  1.8         RD_WHEEL_TRACK     0.31   m
RO_YAW_RATE_LIM   85.9        ⚠ deg/s, NOT rad/s  (= 1.4993 rad/s)
```

> 🔴 **`RO_YAW_RATE_I = 0` is deliberate.** Integral windup was one of the two causes of the yaw
> problem. **Never restore it to 0.1.** Re-read all of these off the FC after every reboot —
> `tools/set_param.py NAME` reads and writes over MAVLink and refuses while armed.

> 🔴🔴 **2026-09-19 — `RO_MAX_THR_SPEED` IS A SHARED DIVISOR, AND IT SILENTLY DETUNED THE YAW AXIS.**
> The feedforward is `FF = sp × track/2 × RO_YAW_RATE_CORR / RO_MAX_THR_SPEED`, so **the FF gain is
> the RATIO `CORR / RO_MAX_THR_SPEED`.** The yaw tune was validated 08-02 at **1.8 / 0.60 = 3.00**.
> G2 moved the divisor to **4.93** on 09-13 and nothing touched `CORR`, so the live ratio is
> **1.8 / 4.93 = 0.365 — 8.22× too small.**
> ⇒ At every rate Nav2 can ask for, FF lands **inside the measured friction deadband** (`steer < ~0.45`
> produces NO rotation; minimum achievable yaw is **~0.67 rad/s** — `rover_yaw_response.md`). Even
> with the P term at full error the output reaches only ~0.20. **THE ROVER CANNOT ROTATE IN AUTONAV
> AS IT STANDS.** T2 never caught this because T2 drives in a straight line.
> ⏭ **PENDING, OPERATOR-APPROVED FOR THE NEXT FLOOR SESSION: `RO_YAW_RATE_CORR` 1.8 → 14.8**
> (14.8 / 4.93 = 3.0020, i.e. the 08-02 ratio restored to 0.07%; param max is 10000, so it is well in
> bounds). Write it **disarmed**, then verify. ⛔ **Do NOT "fix" this by restoring `RO_YAW_RATE_I`** —
> that is the windup path that produced the 21× runaway. With I = 0 the loop is bounded: worst case
> at the executor's 1.0 rad/s clamp is 0.545 steer ⇒ ~1.10 rad/s achieved.
> ⚠️ **Same arithmetic applies to anything else scaled by `RO_MAX_THR_SPEED`** — check the ratio, not
> the gain, whenever that divisor moves.

---

## 6. Odometry and heading

> 🔑 **THERE IS NO VIO ON THIS VEHICLE, AND NEVER HAS BEEN.** Stated plainly because its absence has
> been mistaken for its presence: nothing here performs visual-inertial odometry. Position is
> **wheel ERPM + camera gyro dead reckoning** and nothing else (`wheel_odometry_node`). RTAB-Map
> does **not** supply visual odometry either — `rtabmap_localization.yaml` sets `odom_frame_id: odom`
> ("take odom from TF, not the message"), so it *consumes* this dead reckoning and adds `map→odom`
> corrections on top, exactly like AMCL. Consequences: local, short-range navigation needs no VIO and
> is already served (§13); map-relative navigation depends entirely on RTAB-Map committing those
> corrections, which is **unmeasured** (§9). Adding VIO is not the fix for anything currently known
> to be broken.
>
> ⚠️ **PX4 never knows where it is — by current CONFIGURATION, not by immutable design.**
> 🔑 **2026-09-20: `EKF2_EV_CTRL`=4 = bit 2 only = 3D velocity; horizontal-position fusion is OFF.**
> Adding bit 0 is what would let PX4 fuse an external position — ⛔ but `EKF2_*` is **shared with the
> drone**, so it is an operator decision. Path, preconditions and the VIO-is-not-localization
> warning: `px4_companion_interface.md` §9. `rover-ekf-bridge` feeds the FC **velocity only**,
> via `LocalPositionMeasurementInterface`. Measured 2026-08-10 with the bridge stopped:
> `xy_valid false`, `v_xy_valid false`, `heading_good_for_control false`, `dead_reckoning true`.
> Position lives in ROS, not in the flight controller. Do not look for it there.

**Wheels for distance, a gyro for heading.** This is a skid-steer: it has no steering axle and can
only rotate by forcing all four tyres to scrub sideways. Slip is not a defect to minimise, it is the
turning mechanism — which means `(v_right − v_left) / track` measures a quantity the wheels
**cannot observe at all**.

### Heading source priority

| Source | Drift (stationary) | Status |
|---|---|---|
| `camera_gyro` — Gemini 336L, 195 Hz | **0.0015 – 0.0028 °/s** | ✅ **default**, unaffected by driving |
| `gyro` — PX4 EKF attitude | 0.005 – **1.106** °/s | 🔴 fallback only — erratic, sign flips |
| `wheels` | n/a | ⛔ cannot work — diagnostic only |

### Measured drift — every figure, wall-referenced, rover confirmed stationary

| Condition | Wall says (truth) | Source says | Rate |
|---|---|---|---|
| FC, parked cold, 476 s | −0.07° | −2.46° | **0.005 °/s** |
| FC, at rest after a drive, 96 s | 0° | −18.6° | **0.19 °/s** |
| FC, 111 s after a 0.364 m/s drive | +0.01° | −18.88° | **0.170 °/s** |
| FC, 21 s after a turn | −0.18° | **+23.23°** | **1.106 °/s** ← worst |
| FC, 41 s after a turn | −0.07° | −7.17° | 0.175 °/s |
| FC, one 4-minute session, total | ~0° | **+27.1°** | — |
| **Camera gyro, cold, 9×20 s windows** | — | — | sd **0.0028 °/s** |
| **Camera gyro, straight after driving** | — | — | sd **0.0015 °/s** |
| **✅ `/odom` yaw AFTER THE FIX, 144 s, 538 samples** | +0.060° (= the wall's own noise) | **+0.040°** | **✅ 0.00028 °/s** |

**That last row is the acceptance result.** `/odom` yaw now tracks the wall to within 0.02° over
two and a half minutes — the drift is *below the reference's own measurement noise*, and roughly
**3950× better** than the FC's worst case. Over a 263 s mapping run that is 0.07° of heading error
instead of tens of degrees.

The flight-controller heading was measured, against a wall, inventing **+23.23° in 21 seconds** on a
rover confirmed stationary, and **+27.1° across one 4-minute session**. It is erratic rather than
biased — the sign flips, and it is not proportional to motor effort — so **no gain or offset can
compensate it**.

**The gyros are not at fault.** Three independent IMUs from three vendors do not drift 4000°/hour
together, and the stored `CAL_GYRO*_ZOFF` values are normal (−0.100 / +0.242 / −0.038 °/s). What
degrades is the EKF's **fused yaw**. Two untested suspects:

- the single internal magnetometer (`EKF2_MAG_TYPE=1`, the only yaw observer indoors)
- GPS aiding (`EKF2_GPS_CTRL=7`) — ⚠️ **the publish rate is contradicted and unresolved.** Recorded
  earlier as `vehicle_gps_position` publishing at **3.3 Hz**; measured **0.0 Hz over 6 s on
  2026-08-10**, with one advertised publisher but no messages. Both may have been true when taken.
  **Resolve before using this as evidence either way** — if GPS is silent, it is a weaker suspect
  for the fused-yaw fault than the magnetometer, and the test order should change accordingly.

### Implementation requirements for the camera-gyro path

- Rotate into `base_link` **via TF**, never a hand-derived axis map — a remount must not silently
  invert the sign.
- Integrate **`header.stamp` deltas, never arrival time.** An arrival-time probe under-read rotation
  by up to 4.5% because dropped samples at peak CPU applied the following lower rate across the gap.
- **Refuse to integrate across gaps** (>50 ms) and count them.
- Re-estimate bias from a rolling at-rest window; do not calibrate once.

> ⚠️ **A gyro gives no absolute heading.** It integrates rate. It fixes map-building drift; it does
> not tell you which way is north. Also: this **couples odometry to `rover-camera`**, which is the
> component that degrades silently (§10).

---

## 7. Motion envelope

What this vehicle physically can and cannot do. Plan around it; it will not be tuned away.

### Yaw: a large friction deadband

| steer output | 0.055 | 0.348 | 0.425 | 0.484 | 0.573 | 0.935 |
|---|---|---|---|---|---|---|
| yaw rate (rad/s) | 0 | 0 | 0 | **0.67** | **1.51** | **4.11** |

```
above the deadband:   yaw_rate ≈ 7.6 × (steer − 0.40)   rad/s
minimum achievable:   ≈ 0.67 rad/s  (38 °/s)
time constant:        ≈ 2 s
```

**There is no slow rotation.** Below ~38 °/s the rover does not turn at all; above it, it snaps.
Design for **coarse discrete turns at ~1.2 rad/s**. A short pulse still gives a small *angle* — the
floor is on rate, not on angle — so **tap-and-stop** is how to make small heading changes.

### Speed

Drivetrain reaches ~0.58–0.60 m/s. Mapping and careful work run at 0.15–0.25 m/s. Powered runs slip
~19% against ground truth (§5).

> 🔑 **PX4 Manual bypasses the yaw-rate loop entirely.** Firmware-verified: `manual()` publishes a
> *steering* setpoint; only `acro()` publishes a rate setpoint. So manual drives are **not
> yaw-gated** — but the collision reflex **does not run in Manual either**, and the operator is then
> the only safety layer. AutoNav publishes speed + rate, so the yaw loop gates every AutoNav task.

---

## 8. Perception

A 2D lidar sees one horizontal slice at one height. A depth camera sees a 3D volume ahead. They are
complementary, not redundant — and we only have the second.

| Obstacle | 2D lidar | Depth camera |
|---|---|---|
| Table top, desk edge | ❌ passes underneath | ✅ |
| Chair seat, shelf, overhang | ❌ | ✅ |
| Low box, threshold, cable | ❌ passes over | ✅ |
| Stairs / drop-off | ❌ | ✅ |
| Wall, door frame | ✅ | ✅ |
| **Behind and beside** | ✅ | ❌ **physically cannot** |

The depth camera covers a **92° forward wedge** with ~4 m of usable range. The other **268° is
unmeasurable, permanently**, until a 360° lidar is fitted. That single fact drives most of §11.

### Scan pipeline

```
/camera/depth/image_raw ──▶ depthimage_to_laserscan ──▶ /scan      (has base_link→camera_link TF)
/camera/depth/points    ──▶ pointcloud_to_laserscan  ──▶ /scan_3d   (NO TF, parallel)
```

`/scan` is the one with the transform — **never repoint `rover-scan.service` at `/scan_3d`.**
`/scan_3d` is steadier close in (6 mm versus 74 mm) and agrees to 8 mm at 1.34 m, but it **contains
the rover's own top plate by design** — every consumer must reject its own footprint.

> ⛔ **Radial range cuts cannot express a rectangular body.** A dropped ray reads as *infinite
> clearance*. The scan pipeline was fail-**open** until this was closed with `range_min` 0.31 plus a
> per-ray rectangular footprint reject. **Check any new consumer for the same failure.**
>
> 🔴 **That instruction was already written here, and the collision reflex was still missed.** It
> read `min_x = inf` as "nothing there" and drove into a wall on 2026-08-10 (§10). The warning above
> is not sufficient on its own — a consumer must be checked, not merely warned.

### Scan health — how to tell "sees nothing" from "cannot see"

An empty scan and a blind scan are the same value (`inf`) and must be separated by a *different*
measurement: the fraction of the **whole scan** carrying a valid range. Whole-scan, not sector,
because health must not depend on where the vehicle is pointed — a genuinely empty room also yields
zero returns in the corridor.

| Quantity | Measured 2026-08-10 | Method |
|---|---|---|
| Whole-scan valid rays | **87.5%** (560/640), spread <0.5% | 400 consecutive scans, rover parked, room lit |
| Forward-sector valid rays | **80.4%** (222/276) | same run, ±0.35 rad sector |
| **Blind — lens fully occluded** | **0.1 – 8.2%** steady (mean 3.1%) | **MEASURED 2026-08-10**, two 18 s occlusions on stands, 90 samples |
| Partial occlusion (transition) | up to **29.4%** blind-side, down to **51.2%** healthy-side | same run — the hand entering/leaving the FOV |

> ⚠️ **"Blind ≈ 0%" was an assumption and it was wrong.** Measured steady blind is 0.1–8.2%, not 0.
> Margin to the threshold is **~4×**, not infinite. The transition band (29.4% ↔ 51.2%) is where a
> *partially* covered lens sits, and 0.35 falls inside it — which is the intended behaviour: as
> validity falls the gate errs toward blocking.

⇒ **Threshold 0.35** (`collision.min_valid_fraction`), ~2.5× below healthy and ~4× above blind.
Anything that destroys returns — a starved camera, a non-reflective surface, an obstacle inside the
0.308 m depth minimum — drives this **down**, so the gate fails safe. Cost: a genuinely open space
deeper than `range_max` also reads low and blocks. That is the correct direction to be wrong.

### 8.1 The reflex is two sources since 2026-12-20, hardened 2026-12-21

`autonav_mode/mode.hpp` blocks forward on the **camera** (`/scan`) **or** the **D500 lidar**
(`/scan_lidar_raw`). The lidar can never release a block the camera holds. Hardened after a Codex
review on 2026-12-21 (`~/pxlabs_docs/ROVER_REVIEW_2026-12-21.md`, verification
`CLAUDE_VERIFY_2026-12-21.md`; commits `9275488` `68f51eb` `cdeb139` `0dded76`):

| Rule | Why |
|---|---|
| **Camera hold survives a reverse command and re-activation.** It releases only on a *measured* camera clearance > 0.50 m, or after `/odom` has integrated **0.35 m of reverse travel** (`collision.camera_retreat_release`, floor 0.30). | The camera's blind zone ends **0.294 m past the bumper**, inside the 0.35 m stop distance. An obstacle the rover coasts up to *vanishes* (inf). A reverse command proves nothing; 0.10 m of retreat (first value, caught by the Codex re-review) leaves it still invisible. No `/odom` ⇒ no release by retreat (fail closed). |
| **Camera hold is updated before the lidar gate.** | The lidar gate returns early; an obstacle seen while the lidar was down could otherwise reach the blind zone unrecorded. |
| **Lidar must see the rover's own masts:** ≥ 5 returns inside the body outline (`collision.lidar_min_self_returns`; measured 14–18 per scan, min 14 over 119 scans). | The driver writes **NaN for "no return" and for a fault alike**, so a full-length all-NaN scan looked like open space. That is why the reflex reads the **raw** topic: the self-filter removes exactly these returns. |
| **Self-filter has no front margin** (`scan_self_filter.py` `margin_front` 0.0). | A +3 cm front margin blanked the first 30 mm past the bumper. Raw and filtered scans are identical in front of the bumper. |
| **All freshness deadlines are on a steady clock;** a frame whose header stamp did not advance (or is zero) is ignored; a backward jump > 2 s re-baselines. | A wall-clock step back made upper-bound-only age tests read fresh. Re-baseline prevents a permanent block after a ROZ-NAV2 restart/clock step. |
| `rover-lidar` launch: any child exiting ends the launch ⇒ systemd restarts it (`4603785`). | A dead driver otherwise left the unit "active" and the reflex blocked until a manual restart. Measured: killed driver → clear again in 7.4 s. |

**Accepted residuals:** a publisher alternating two old frames ≥ 2 s apart passes the replay guard
(no absolute age test, which would depend on cross-Pi clock sync); a lidar blind only in the forward
sector while still seeing the masts reads as open space (the camera covers the front).
**Not yet tested live (disarmed):** a box < 0.35 m ahead holding the camera block, released only after
~0.35 m pushed back; a physically covered lidar → `BLOCK forward (lidar stale/blind)`.

---

## 9. Mapping and localization

**RTAB-Map RGB-D, not slam_toolbox.** slam_toolbox does 2D scan matching and needs a 360° ring; 92°
gives it too little overlap. RTAB-Map matches visual features in 3D and closes loops by *recognising
places*, which is designed for a narrow forward FOV. **The limitation is the algorithm choice, not
the sensor.**

### Pipeline

```
record a bag on the Pi  ──▶  replay-map at 0.3× (ROS_DOMAIN_ID=42)  ──▶  localize on the Pi
```

Live-streaming RGB-D off the vehicle is not viable: `image_transport` offers only `raw_pub` here, so
it is ~100 Mbit/s rather than 13. **SD write ceiling is 27.4 MB/s**, which is why mapping bags are
recorded at 15/15 fps (17.3 MB/s) rather than 30/30 (~34 MB/s).

### What made the difference

| Cause | Effect on the map | Fix |
|---|---|---|
| FC heading drift | up to 1.1 °/s of phantom rotation | camera gyro (§6) |
| 19% odometry over-report | **every wall drawn several times** — 4.3 m of error in a 3.2 × 3.9 m room | `erpm_to_ms` (§5) |
| Plate mask silently ignored | 11.8% of the cloud was the rover's own body, traced along the driven path | `Grid/DepthDecimation: 2` |

> ⚠️ **The decimation trap — the rover maps its own body.** `Grid/DepthRoiRatios` crops the bottom
> 35% of each frame to hide the rover's top plate. RTAB-Map requires the cropped height to divide
> **exactly** by `Grid/DepthDecimation`. At 640×360 the crop leaves 234 rows, and 234/4 = 58.5 — so
> the mask was **discarded on every frame**. 234/2 = 117 works. **Recheck whenever the colour height
> changes.**
>
> **Two independent ways to recognise it:**
>
> - **Visually — how it was actually caught.** The plate is drawn at *every position the rover
>   occupied*, so the map shows **a trail through the floor tracing exactly where the vehicle drove**.
>   The operator spotted this by eye before any log was read. **31,299 of 266,053 points = 11.8% of
>   the cloud** in `house_map_v4`.
> - **In the log.** `util3d.cpp:1251::cloudsRGBFromSensorData() Cannot apply ROI ratios [...] cannot
>   be divided exactly by decimation parameter (4). Ignoring ROI ratios...` — **once per frame**, 740
>   times in one 488 s replay. Loud, and dismissed as noise for weeks.
>
> ⚠️ Earlier notes recorded this as a *"real parameter gap, **negligible effect**"*. **That assessment
> was wrong and is withdrawn.** `tools/map_review.py` now strips the rover body unconditionally, so a
> map review survives the bug recurring.
>
> ⚠️ **Unproven:** it was further claimed that the plate marks the driven corridor as *obstacle* and
> would wall Nav2 in. The grid comparison does **not** support that — ray tracing from later poses
> clears what the plate marked from earlier ones. The **cloud** contamination is measured; the
> **grid** consequence was inference and is withdrawn pending evidence.

### Localization settings that matter

`RGBD/MaxOdomCacheSize: "0"`. The default requires a second localization corroborated against the
odometry travelled in between; with a drifting heading that never converges and localization waits
indefinitely. Setting 0 accepts the first fix. **Once heading is trustworthy this is worth
revisiting** — corroboration is a real quality filter when the odometry deserves trust.

---

## 10. Known faults

| Fault | Signature | Action |
|---|---|---|
| 🔴🔴 **`RO_ACCEL_LIM`/`RO_DECEL_LIM` slew the MANUAL stick — releasing it no longer stops the rover** *(caused a HARD WALL HIT 2026-08-14; REVERTED to −1 the same day)* | Under RC Manual, the rover keeps driving under power after the stick is centred. Nothing errors, the stick feels normal, and **the collision reflex does not intervene because it gates AutoNav setpoints, not the operator** | ⛔ **KEEP BOTH AT −1.** Verified in `~/PX4-Autopilot` `a52c38b07d`: `control_mode.cpp:55` sets `flag_control_allocation_enabled` in `NAVIGATION_STATE_MANUAL` ⇒ `RoverDifferential.cpp:154` runs `DifferentialActControl` ⇒ `DifferentialActControl.cpp:75` slew-limits the **raw stick throttle** via `RoverControl::throttleControl`. Decel slew = **`RO_DECEL_LIM / RO_MAX_THR_SPEED`** = 0.5/0.60 = 0.833 /s ⇒ **1.2 s of powered travel after "stop"** (~0.5 m at the ~0.9 m/s this rover reaches) **plus** the ~0.30 m coast ≈ **3× the manual stopping distance**. At −1, `RoverControl.cpp:70` passes the stick straight to the motors and the cut is instant. 🔑 **A rover param is scoped by the `flag_control_*_enabled` bits, NOT by its description** — the firmware doc says "auto modes" and that is incomplete. 🔑 **"Not verified on the vehicle" ≠ "not active".** → `setup_manual` §A7 · `px4_param_audit.md` §4 |
| 🔴 **Speed commands are not honoured — the vehicle runs far faster than asked** | Commanded vs measured, 2026-08-12/13: **0.05 → 0.140 · 0.06 → 0.146 · 0.25 → ~0.9 m/s.** The ratio *grows* with the command, and there is a floor near **0.14 m/s** — the rover cannot be asked to go slower. Nothing errors; the setpoint is emitted correctly and the wheels simply spin faster than commanded. ⚠️ **The 0.05 figure was recorded as "~0.11" until 2026-08-13 — that was `/odom`, which under-reads.** The true value against the tape-validated bumper ruler is **0.140 m/s, 2.80×**. 🔬 **The speed CONTROLLER is exonerated** (`tools/speed_command_test.py`, 3301 samples, 2026-08-12): throttle **never saturated**, slope **−0.0014/s** against the **+0.0050/s** an integral windup would produce, and the loop cut throttle to **0.032 against a 0.083 feedforward** — it saw the overspeed and fought it. ⛔ **Do NOT re-propose integral windup, a dead EKF feedback, or `RO_SPEED_I=0` as the fix; all three are disproven.** Look DOWNSTREAM of the speed controller (allocation / ESC / `erpm_to_ms`) | ⛔ **SAFETY-CRITICAL, not tuning.** Stopping distance is set by the coast, so the vehicle cannot be commanded to stay inside the speed band its own stopping distance requires. **This is what drove the rover into a wall on 2026-08-12**: a run sized from a 0.25 m/s command executed at ~0.9 m/s and stopped 0.020 m short. ⛔ **Gate every moving test on measured `/odom` speed, never on the command** (`--max-measured-speed`). Suspect the PX4 rover-module speed scaling (`RO_*`) |
| 🔴 **THE 0.14 m/s FLOOR IS `RO_SPEED_TH` — MECHANISM FOUND 2026-08-13** | The rover cannot be commanded below ~0.14 m/s. **Cause, from the flashed firmware:** `DifferentialSpeedControl.cpp:105` — `_vehicle_speed = norm > RO_SPEED_TH ? ... : 0.f` — **forces the feedback speed to EXACTLY ZERO below `RO_SPEED_TH` (0.10 m/s).** The loop then believes the rover is stopped and re-accelerates. Proven from the 3329-sample run `speed_cmd_20260812_231229.json`: EKF speed **pinned in 0.096–0.118** straddling the 0.10 boundary; throttle modulating **0.0258 (feedback live) ↔ 0.0531 (feedback zeroed) = 2.06×**, switching precisely on that boundary. Solving `thr = FF + P·(sp−v_fb) + I` for the integral predicts the live branch to **4 decimals** (0.0258 vs 0.0258) and the zeroed branch to **1%** (0.0779 vs peak 0.0794). ⚠️ **`/odom` under-reads ~23% at crawl, so a believed 0.10 floor is a TRUE ~0.136 m/s.** | **You cannot command below `RO_SPEED_TH` — it is structural, not tuning.** Lowering it does not help on its own: the feedback below it is corrupted by the ESC dropout anyway. ⛔ **Do NOT conclude `RO_MAX_THR_SPEED` is wrong from this data** — see the row below |
| ⛔ **The plant gain CANNOT be identified from a closed-loop run** *(method trap, cost a wrong answer 2026-08-13)* | Dividing mean speed by mean throttle in the closed-loop speed run gives "G = 4.47 m/s per unit throttle vs `RO_MAX_THR_SPEED` 0.60, understated 7.4×". **It is an artefact.** Lag correlation on the same run: all `|r| ≤ 0.28`, with a **negative simultaneous term (−0.27, the controller cutting throttle when fast)** and a **positive short-lag term (+0.28, the plant responding)** of near-equal size — they cancel. Binned throttle-vs-ERPM shows throttle varying **8×** with essentially **no** ERPM response. | 🔑 **In closed loop, throttle is a FUNCTION of the error, so regressing speed on throttle recovers the CONTROLLER, not the plant.** Identifying `RO_MAX_THR_SPEED` needs an **open-loop** throttle sweep (RC Manual, stepped throttle, logged ERPM). ⛔ **The 7.4× claim is RETRACTED — do not act on it** |
| 🔴🔴 **`si_motor_poles` and `erpm_to_ms` are a LINKED PAIR — changing one silently breaks odometry 2×** | `canard_driver.c:494` divides the reported RPM by **each VESC's own flashed `si_motor_poles`**. That value is currently set to **half the true pole count** (pole-**pairs** entered where the pole **count** belongs), giving R = 2. `erpm_to_ms` has been silently absorbing it and lands on the right answer. | ⛔ **"Fixing" `si_motor_poles` to the true count in VESC Tool HALVES the reported rpm and makes `/odom` read 2× short — with no error logged anywhere.** PX4's speed loop is fed from `/odom` via `rover-ekf-bridge`, so this lands directly in the control and safety path. **Neither value may change without the other, in the same commit.** Same applies to swapping an ESC or a motor with a different pole count. ✅ **All four ESCs verified on the SAME scale 2026-08-13** (right-front 120.71 sits inside the left-side spread), so `wheel_odometry_node` is averaging like with like |
| ⚠️ **An `/odom`-denominated distance limit is not a limit at crawl** | A `--max-travel` backstop reads in `/odom` metres, and `/odom` under-reads **22%** below ~0.15 m/s, so a 1.70 m limit only fires after ~2.2 m of real ground. | Use a backstop that does not depend on odom scale — clearance (`--min-bumper`). Applies to any guard built on `/odom` distance |
| **A disarmed external mode reads as selected but is NOT RUNNING** | `nav_state` = 23 and QGC agree the mode is chosen, yet `/fmu/in/rover_speed_setpoint` is **silent** and `"AutoNav activated"` never appears in the journal. `px4_ros2` sets `is_active` only when `nav_state` matches **and** (`armed` OR `activate_even_while_disarmed`) — `ModeBase::vehicleStatusUpdated`. Library default is **false**, so `updateSetpoint()` is never called. 🔑 **A silent setpoint topic then looks exactly like a reflex that held — this is a false-PASS generator, and it produced one aborted run on 2026-08-11.** | Fixed for AutoNav: constructed with `activateEvenWhileDisarmed(true)`, so the loop runs disarmed with the wheels unable to turn. **Never read a quiet setpoint topic as evidence; prove the channel carries a non-zero baseline first** |
| **`/scan` dies and `rover-scan` still reads `active`** | Kill `depthimage_to_laserscan_node` (S2 does this deliberately) and `/scan` **never comes back**, while `systemctl is-active rover-scan` says `active` and `Restart=always` never fires. Cause: the unit's MAIN process is the *launch*, which survives on its other child, the `static_transform_publisher` — so systemd sees a healthy unit. Cost 10 minutes of a dead sensor on 2026-08-11. | `sudo systemctl restart rover-scan`, then **verify `/scan` is actually publishing**. ⛔ `is-active` is not evidence for any multi-node launch unit |
| **Camera colour collapses under CPU load** | Colour rate falls (19.9 → 11.2 Hz in six minutes) while depth holds. Every health check still passes; no error logged. | Measure the colour rate; restart `rover-camera` |
| **Half-dead camera restart** | Unit active, parameters answer, gyro and accel streams start — **depth and colour never do**, silently. `systemctl is-active` does not catch it. | Restart again; verify with `tools/camera_restart_check.py` |
| **`/odom` dies at rest** | VESCs doze; only address 13 stays online. Intermittent. | Handled — `publish_at_rest` emits a genuine zero-velocity sample |
| **Tooling steals cores** | `claude` 55–86%, its npm update check 84%, the pemmican MOTD hook 100% | Both hooks disabled; `tools/cpu_catcher.sh` traps the rest |
| **Glossy dark surfaces** | A blue steel almirah maps ~1.5× thicker than matte walls and lands closer than it is. *Suspected, not proven.* | Errs toward the rover — **fails safe** for navigation |
| 🔴 **Collision reflex fails open on a fresh-but-empty scan** *(FIXED 2026-08-10, awaiting validation)* | Alternating `BLOCK`/`clear` in the collision-diag log with **`scan_fresh=yes` throughout**, each `clear` reading `bumper=inf`. The rover creeps ~0.3 m closer per cycle. | Perception-health gate, §8. **Recognition cue: `collision-diag: BLOCK forward (BLIND)` with `scan_fresh=yes`** |
| 🔴 **Losing position mid-run may leave the rover DRIVING at its last AutoNav throttle** *(found 2026-12-24 by READING firmware `a52c38b07d` — ⚠️ NOT TESTED on the rover)* | **The rule PX4 enforces:** AutoNav uses `RoverSpeedRateSetpointType` (`velocity_enabled = true`, `local_position_is_optional` false), so the interface library makes **local position (strict)** a mode requirement (`px4_ros2_cpp/src/components/mode.cpp:269-272`). Strict = valid AND `eph` < `COM_POS_FS_EPH` (5 m) (`estimatorCheck.cpp:664,733`); it is enforced **ARMED for the whole run**, not just at arming. **The fallback chain when `eph` passes 5 m:** `failsafe.cpp:699` → RTL; RTL needs strict position too (`mode_requirements.cpp:136`), so `framework.cpp` falls through to **Land**, which needs only a *relaxed* (any valid) position (`mode_requirements.cpp:179`); fully invalid → **Descend**. **Why the rover may not stop:** `RoverDifferential.cpp:103-131` has no Land/Descend case (`default: break`), so no new setpoints are generated. The control-flag change calls `reset()` (`:70-77`), which resets the position/speed/attitude/rate controllers (speed setpoint → NaN, so no new throttle is published) but **not `DifferentialActControl`**, which keeps its last `_throttle_setpoint` (`DifferentialActControl.cpp:59-62`). Only disarm calls `stopVehicle()` (`:90-93`). ✅ **Simulator 12-25: the throttle IS kept, but PX4 disarms after `COM_DISARM_LAND` (2 s)**, setup_manual §C6c. PX4 has **no rover-correct "wait"** on position loss. | **Until a wheels-UP test settles it (arming ⇒ operator's explicit go): no armed AutoNav outdoors without a hand on RC kill `ch12`.** The operator's GPS-degrade requirement (2026-12-24: **WAIT, or keep navigating on odometry/VIO — never on a bad position**) cannot come from PX4. **WAIT** = companion code that watches `eph` and stops **before** 5 m (no param). ✅ **BUILT 2026-12-24, offline, NOT deployed:** two layers. (1) `rover_nav_manager` stops the leg at `eph` > 3.0 m (`waiting_position`, plan kept). (2) `autonav_mode` `position_wait.*` (`position_wait.hpp`, default **OFF**): zero output above `eph` 3.5 m, or when the position is stale / not valid / NaN; release only after ≤ 3.0 m for 3 s. So the throttle PX4 holds after Land is zero. 5 unit tests; the zeroing path inside `updateSetpoint()` needs a wheels-UP check on the FC before it counts. ⚠️ Enabling it can block indoor runs where `eph` sits at 3.5-5 m. **Keep going** needs one of two OPERATOR decisions: (a) `EKF2_EV_CTRL` 4→9 so PX4 receives our fused position (⛔ `EKF2_*` SHARED WITH THE DRONE); (b) mark local position optional in `autonav_mode` (code only) — PX4 then stops policing position and the companion alone owns "position bad → stop". Posted to WSL: `pxlabs_docs/codex/outbox/2026-12-24_outdoor_autonav_questions.md` |

> 🔴 **THE 2026-08-10 00:30 WALL CONTACT — the reflex drove the rover into a wall while working
> exactly as written.** It is a **ratchet**, and the threshold was never wrong:
>
> ```
> BLOCK bumper=0.35 raw=0.68 → clear bumper=inf → BLOCK 0.11 → clear 0.38 → BLOCK 0.26 → clear inf → BLOCK 0.08
> ```
>
> It blocked at exactly 0.35 m **whenever it could see**. Between glimpses the corridor returned
> **zero valid rays** ⇒ `min_x = inf` ⇒ `frontClearance() = inf` ⇒ `inf > clear_distance` ⇒
> `_blocked = false` ⇒ forward permitted. The existing fail-safe covered a **stale** scan
> (`if (!scan_fresh) return _require_scan`); it did not cover a **fresh but empty** one. `mode.hpp`
> even stated the assumption in a comment: `_front_min_range = min_x; // inf => nothing in the corridor`.
> **"Cannot see" was being read as "nothing there."**
>
> **Fix (2026-08-10):** a perception-health gate placed *before* the clearance test, so a blind frame
> can never reach the release branch and clear a block earned by the last frame that could see.
> Constants and rationale in §8; threshold is the parameter `collision.min_valid_fraction`.
>
> ❓ **Still not established: why the wall vanished from the scan.** Candidates — inside the 0.308 m
> depth minimum, poor IR return off that surface, or the wall leaving the ±20° corridor as the rover
> yawed. The gate holds regardless of which it was, but the cause is a separate open question.

> ⛔ **A restart does not clear a CPU-starvation latch.** The documented video-pipeline failure is
> identical in appearance to a wedged camera and is cured only by removing the CPU contention first.
> **Stop the competing consumers, then restart.**

---

## 11. Inviolable rules

These follow from physics and geometry, not from preference. **Each has already cost something.**

1. **Never reverse into unseen space.** The depth camera is forward-only and the collision reflex
   cannot see behind. There is no sensor that would catch it. Reversing is an operator-supervised
   action, never an autonomous one.

2. **Never clear a spin from any `/scan`.** A 92° wedge cannot certify the 268° the rover would
   rotate through.

3. **Nav2's default spin and back-up recoveries must stay deleted.** They are precisely the two
   manoeuvres this vehicle cannot clear. A stock Nav2 config reintroduces them silently.

4. **The kill switch must be proven in AutoNav before every armed autonomous campaign.** ✅ Passed
   2026-07-22, re-confirmed 2026-08-10 (§12). It is the backstop for every armed test after it, so
   re-confirm it after any change to the mode, the setpoint type or the tune — not once, forever.

5. **Never key a camera by `/dev/videoN` or by-id.** Use `usbcam-<vidpid>-<serial>-i<iface>`. The
   Orbbec's video nodes appear and vanish with `rover-camera`, and the Pi's own `rpivid` and
   `pispbe-*` devices renumber them.

6. **Never record resolution, frame rate or bitrate as fact.** Read them live. **Negotiated is not
   delivered** — colour has negotiated 30 fps while delivering 8.

7. **Absence of a return is not absence of an obstacle.** Every perception consumer must distinguish
   "nothing is there" from "I cannot see", because both arrive as the same value. A consumer that
   treats `inf`, an empty scan or a dropped ray as *clearance* is fail-**open**, and this vehicle has
   now produced that bug twice — once in the scan pipeline (§8), once in the collision reflex, where
   it caused a wall contact (§10). **Gate on sensor health before acting on sensor value.**

---

## 12. Test ladder and status

> **Status 2026-12-26** (first goal from G-Control, what is installed, what is still open): [`autonav_goal.md`](autonav_goal.md), Revision 2026-12-26.

Safety tests gate capability tests. **Pass criteria, not opinions.**

| ID | Test | Pass criterion | Status |
|---|---|---|---|
| **S1** | Kill switch in AutoNav | Wheels stop immediately, disarms | ✅ **PASSED** 2026-07-22, **re-confirmed 2026-08-10** — see below |
| **S2 stands** | Sensor loss gates a real setpoint (disarmed) | Emitted speed forced to 0 while blind, and **non-zero while seeing** | ✅ **PASSED 2026-08-11** — `tools/s2_stands_test.py`. Baseline 0.150 seeing → 0.000 under two covers, 30 consecutive blocked samples, zero leakage, recovery ≤1 s. Needed `activateEvenWhileDisarmed(true)` (§10) |
| **S2 floor** | Sensor loss while actually driving | Forward blocked within 0.5 s of losing `/scan` | ✅ **PASSED 2026-08-11** — armed, floor, 0.08 m/s, `tools/s2_sensor_loss_test.py`, **3 runs**. Decision latency (last `/scan` → emitted setpoint zero) **509 / 514 ms** against a 500 ms `scan_timeout` — ~10 ms of overhead, twice. Wheels reached zero **1000–1078 ms** after the last scan in all three |
| **Standoff ≥300 mm from a WALL** | Drive at an obstacle, `/scan` healthy | Settled bumper clearance ≥ 0.30 m | ✅ **PASSED 2026-08-12, n=3, and TAPE-CONFIRMED** — `tools/collision_standoff_test.py`. Settled **0.315 / 0.316 / 0.342 m** by `/scan`; the third taped **0.345 m**. Trigger fires within **1–6 mm** of the 0.350 m spec every time. ⚠️ **The pass carries a SPEED BOUND**: at ~0.11 m/s it leaves 0.345 m — ⚠️ **but that 0.11 was `/odom`-derived, and `/odom` under-reads ~21% at crawl (confirmed 2026-08-13), so the true speed was probably ~0.14 m/s. NOT re-measured; the standoff distance itself was taped and is unaffected, but the speed it is conditional on is understated**; at **~0.9 m/s it left 0.020 m and the rover CONTACTED the wall** (2026-08-12). The threshold is not what sets standoff — **the coast is**, and the coast scales with speed |
| **S2b** | Camera loss (`rover-camera` killed) | Forward blocked; heading loss handled | ⬜ untested — harsher than S2: loses `/scan` **and** the heading gyro together, a risk created by making heading depend on the camera (§6) |
| **S3** | Yaw loop diagnosis | Open vs closed loop | ✅ solved — friction deadband + windup |
| **T1** | Speed tracking, 5 s at 0.2 m/s | Sustained `/odom` within ±20% | ✅ validated |
| **T2** | Straight goal, clear 2 m corridor | Arrives within 0.20 m, no collision stop | ✅ **PASSED 2026-09-15/16, n=3, TAPE-ADJUDICATED** — corridor venue, `tools/t2_straight_goal_test.py`, armed AutoNav (`nav_state=23`). Taped arrival **2.130 / 2.025 / 2.000 m** against a 2.0 m goal at **0.15 / 0.25 / 0.75 m/s** ⇒ error **+0.130 / +0.025 / 0.000 m**, all inside ±0.20 m. **Reflex silent on all three.** Tracking: lateral **+0.033 / +0.036 / +0.023 m**, yaw **+2.08 / +2.02 / +1.56°**. 🔑 Accuracy IMPROVES with speed. ⚠️ The 0.75 m/s run exceeded the §13 speed permission — see there |
| **T3** | One offset obstacle | Routes around, keeps inflation clearance | ⬜ not run |
| **T4** | Fully blocked corridor | Stops cleanly, reports failure, **does not spin or reverse** | ⬜ not run |
| **T5** | Dynamic obstacle | Stops before contact | ⬜ not run |
| **T6** | Map build + re-localize | Pose recovered after restart, no operator input | ⚠️ map good; **pose not fairly measured** |
| **T7** | Return to base | Routes home from an arbitrary mapped point | ⬜ not run |

> ✅✅ **S1 RE-CONFIRMED END-TO-END 2026-08-10 on the current stack.** With `rover-ekf-bridge`
> running, AutoNav engaged and held (`nav_state 23`), the rover drove at 0.15 m/s reaching
> **155 rpm peak**, ch8 was hit, and it **disarmed with the wheels at zero in the same 50 Hz
> sample** — measured latency 0 ms, i.e. **under 20 ms**, which is the resolution limit of the
> measurement rather than the switch. `rover-autonav-mode` did not restart during the run.
> Tool: `tools/s1_kill_test.py` (never arms, never disarms; aborts before motion if AutoNav
> does not hold). This reproduces the July result on the camera-gyro heading, the corrected
> odometry scale and the current tune.
>
> ✅ **S1 originally passed 2026-07-22 — the "untested" record was wrong.**
> The L2 floor test log records *"kill switch (ch8) works ARMED inside AutoNav — now confirmed
> live"*, and independently, during a software-armed run in the same session the rover drove at a
> wall and the operator *"stopped it with the KILL switch (ch8) before impact"*. Ch8 stopped a
> moving, armed rover in AutoNav, twice evidenced.
>
> 🔑 **The precondition, and why it looked broken again on 2026-08-09:** AutoNav uses
> `RoverSpeedRateSetpointType`, whose configuration sets `velocity_enabled = true`, so PX4 requires
> a valid local **velocity** estimate. Indoors the only source is **`rover-ekf-bridge`** — the
> July run records *"rover-ekf-bridge started → v_xy_valid true → AutoNav arms"*. With the bridge
> disabled, `failsafe_flags` reads `local_velocity_invalid: true`, and PX4 — which relaxes mode
> requirements while disarmed and enforces them armed — refuses the switch. Measured: disarmed
> `DO_SET_MODE 4/11` → nav_state 23 and holds; armed → refused, as is every other mode.
>
> ⇒ **S1 is not a pending test. It is a passed test with a precondition that must be restored
> before any AutoNav run: the bridge must send (on the FLOOR only — the limit-cycle hazard is
> wheels-UP), `v_xy_valid` true, then arm.** Since 2026-12-26 it starts at boot and sends after the floor confirmation in G-Control (setup_manual C10.3).

```
S1 kill ─▶ S2 sensor loss ─▶ T1 speed ─▶ T2 straight goal
                                             │
     S3 yaw ─────────────────────────────────┴─▶ T3 ─▶ T4 ─▶ T5 ─▶ T6/T7
```

---

## 13. Fitness assessment — dated

**A verdict is only meaningful with a date on it.** This section records what was fit for use, when,
and on what evidence. Re-assess rather than assume; supersede rather than edit in place.

### 2026-08-10

| Subsystem | Verdict | Evidence |
|---|---|---|
| **Odometry (heading)** | ✅ **fit** | drift **0.00028 °/s** (144 s parked, below the wall's own 0.06° noise) · scale **0.04–0.47%** over three full circles at 6.1, 9.3 and 19.5 °/s · unaffected by driving |
| **Odometry (distance)** | ✅ **fit** | ~**2.4%** residual after the `erpm_to_ms` correction, from 5 wall-referenced runs (was 19%) |
| **Map `house_map_v4` — visual / cloud layer** | ✅ **fit** | operator-verified: shape, objects and floor correct, **walls single**. One object (a glossy steel almirah) maps ~1.5× thick and closer than reality — errs toward the rover, so it fails safe. **This is the layer localization matches against** |
| **Map `house_map_v4` — 2D occupancy grid** | ⚠️ **NOT ESTABLISHED** | 🔑 **one database, two products, only one verified.** The operator check validated the cloud; the grid a *planner* consumes was never examined. Known grid-specific problems: the rover's own plate was 11.8% of the cloud (fixed only for FUTURE maps via `Grid/DepthDecimation: "2"`), and the v5 reprocess gained ray-tracing spikes and **was not adopted**. Check the grid before blaming a planner |
| **Localization** | ❌ **NOT MEASURED** | both 2026-08-09 attempts were invalid — one truncated window, one starved camera. Do not quote a figure until it is re-run per §14 |
| **Localization — corrections committed?** | ❌ **RECORDED FAILURE, UNRESOLVED** | `rtabmap_localization.yaml` records relocalization firing **4 good fixes in 12 min and committing NONE** — `map→odom` did not move. Accuracy is irrelevant if the transform never updates. **This single unknown gates all map-relative navigation**, and costs one run to settle |
| **Collision reflex — perception gate (sensing)** | ✅ **VALIDATED 2026-08-10** | occlusion test on stands, two 18 s covers: validity 87.5% → 0.1–8.2%, gate blocked continuously, recovered to clear in **≤0.5 s** both directions. **The run reproduced the ratchet**: while blind the corridor reported `0.52 → 0.34 → 0.78 → inf → 0.62 → inf → 2.63`, every one of which the *ungated* logic would have read as clearance |
| **Collision reflex — blocking motion (acting), SETPOINT** | ✅ **VALIDATED 2026-08-11** | S2 stands, `tools/s2_stands_test.py`, AutoNav engaged **disarmed** at 0.15 m/s commanded. Baseline 27 s seeing → emitted setpoint **0.150** (this control is what makes the zeros meaningful); two covers → **0.000** at **0.0–3.8%** validity, **30 consecutive blocked samples, zero leakage**, recovery inside one sample (**≤1 s**, the sampling period). Required `activateEvenWhileDisarmed(true)` — see §10 |
| **Collision reflex — blocking motion (acting), WHEELS** | ✅ **VALIDATED 2026-08-11** | S2 floor, armed, 0.08 m/s, 3 runs. On sensor loss the wheels stop: **decision 509 / 514 ms** (n=2, 5 ms spread) vs a 500 ms `scan_timeout`; **coast 569 / 486 ms** (83 ms spread — mechanical, not the reflex); total 1000–1078 ms (n=3). 🔑 **The two halves have OPPOSITE fixes** — a slow decision means `scan_timeout`/update rate, a slow coast means a speed limit or braking — so never quote the combined number as the reflex's latency |
| **Stopping DISTANCE from a wall (≥300 mm)** | ⚠️ **MEASURED ONCE, BY 15 mm, ONE WITNESS** | 2026-08-11: fired at 0.347 m, coast 0.034 m, **settled 0.315 m vs 0.300 required**. The reflex triggers where it says it does (3 mm error). But the margin is 15 mm, n=1, and **`/scan` is the only witness** — no tape. 🔑 **The coast model predicted it**: ½·v·t with the S2 coast time gives 0.036 m against 0.034 m measured, so coast *is* the term that sets standoff, and it scales with speed |
| **Speed tracking at CRAWL** | 🔴 **BROKEN — but the CONTROLLER is not the culprit (2026-08-12/13)** | Commanded **0.060 m/s**, actual **~0.146 m/s** — **2.4×**. Instrumented re-test at **0.050** gave **0.140 m/s = 2.80×** (`tools/speed_command_test.py`, 8.1 s, 3301 samples, armed, floor, EKF bridge up). 🔑 **The speed loop is working and losing**: no throttle saturation (0/3301), slope −0.0014/s (windup predicts +0.0050/s), throttle held at **0.032 vs a 0.083 feedforward**. So the loop *detected* the overspeed and cut throttle by 2.6× — and the rover still ran 2.8× the command. ⇒ the fault is **downstream** (allocation / ESC / `erpm_to_ms`), not in the PID. There is a floor near **0.14 m/s**. ⚠️ **PX4's feedback is CIRCULAR**: `rover-ekf-bridge` feeds the EKF from `/odom`, so the controller inherits `/odom`'s under-read and regulates to a speed **~21% faster than it believes**. That sits in the safety path. ⛔ **You cannot buy standoff margin by slowing down** |
| **`/odom` scale is SPEED-DEPENDENT** | 🔴 **CONFIRMED 2026-08-12 — this is the answer to the 17%** | Two runs at the same wall, ~8× apart in speed: at **~0.9 m/s `/odom` over-reads +5%**; at **~0.11 m/s it under-reads −22%** (−22.3% after the `/scan` scale correction), reproduced twice. One mechanism fits: **wheel slip rising with speed.** Implied constant **0.00366 at speed** vs **~0.0049–0.0051 at crawl**. The fast figure sits beside the configured **0.003900**, which is why `house_map_v4` — built at normal driving speed — taped true. 🔑 **`erpm_to_ms` cannot be "fixed" with a new single number**: any correction must be speed-aware, or it breaks the regime the map was built in. ⚠️ The crawl figure **exceeds the geometric 0.004633**, which slip cannot do — so either the assumed 0.1524 m wheel diameter is small or the 516.7 ERPM-s/5-rev figure is off. **Unexplained; do not fit a story to it**. ✅ **THIRD MEASUREMENT 2026-08-12/13 agrees**: during the speed-controller run `/odom` read **0.111 m/s** against a bumper-derived **0.140 m/s** — **under-reads 20.9%** at crawl, a third independent reproduction of the ~22%, and this time the ruler itself was tape-validated to 1 mm afterwards. ⚠️ **`/odom` also LOOKS like stick-slip at crawl and is not**: it swung with CoV **0.30** and dipped to 0.070 while the bumper showed steady 0.13–0.15 (CoV 0.124). **ERPM is coarsely quantised at low rpm** (observed values 1, 5, 7, 8, 11, 12 …) and `/odom` inherits every step. 🔑 **Never diagnose a mechanical fault from `/odom` velocity at crawl — I nearly recorded a drivetrain stick-slip fault that does not exist**. ✅ **FOURTH MEASUREMENT 2026-08-13, the cleanest yet** — `tools/wheel_erpm_log.py`, RC **Manual** (open loop, no arming by the companion, no EKF bridge), 21.97 s, **100% coverage, 0 gaps**, operator taped both ends (1.973 → 0.042 m). Travel **1.931 m taped vs 1.928 m by `/scan`** — 3 mm. **`erpm_to_ms` = 1.931 / 450.5 ERPM-s = 0.004286** at **0.088 m/s** ⇒ `/odom` under-reads **9.2%**. ⚠️ **THIS CONTRADICTS THE SLIP STORY**: 0.088 m/s → −9.2% but 0.140 m/s → −20.9% — **SLOWER gave LESS under-read**, the opposite of slip rising with speed. The runs differ in more than speed (Manual open-loop vs AutoNav closed-loop). **Two points; do not fit a curve to them.** 🔬 **DEADBAND HYPOTHESIS DISPROVEN**: 50% of per-wheel samples read under the 5-ERPM deadband and it costs the integral **0.37%** — zeroing a wheel that reads 2 removes 2, so the deadband is *arithmetically* incapable of a 20% error. ⛔ Don't re-propose it. 🔴 **THE REAL SIGNAL DEFECT: 46% of samples read EXACTLY 0 ERPM while the rover was provably moving**, near-identically on all four wheels (46.2/46.7/46.4/46.4%, side asymmetry 1.3%) ⇒ the **ESC's ERPM reporting drops out at low speed**; not a wheel fault. 🔴🔴 **PROMOTED TO ROOT CAUSE 2026-08-13 — this is the WHOLE crawl error, and the scale is innocent.** With the corrected slip-free constant (§5), `erpm_to_ms` accounts for **~0%** of the 23.3% crawl under-read and the dropout for **~24%**. ⛔ **Stop looking at the scale constant; this is the defect.** 🔑 **NEW LEAD — severity varies PER ESC, not just with speed:** hand-spun at ~1 rev/s, addr 10 dropped only **31.4%** zeros while addr 11/13 dropped **42–57%** — and addr 10 was spun *slower* (mean 96.6 vs 103–133 rpm), so a pure low-speed effect predicts the opposite. ⚠️ **Distinguish GENUINE STILLNESS from dropout before quoting a zero fraction**: in the 2026-08-13 hand spins most zeros were real pauses, and interpolating across the true dropouts changed the integral by only **2.4%**. A raw "47.9% zeros" figure badly overstates the loss. ⛔ **`tools/odom_scale_measure.py` MUST NOT be used at crawl** — its deadband is **40 on the COMBINED mean** vs the node's **5 PER WHEEL** applied at a different stage (its docstring claims they match; they do not), and it would have eaten **15.27%** of this run |
| **Map scale (`house_map_v4`) vs tape** | ✅ **VALIDATED 2026-08-12 — and it vindicates `erpm_to_ms = 0.003900`** | Full-height wall planes measured from the cloud, then taped: **Y mapped 3.200 m vs taped 3.1 m** (map **+3.2% large**); **X mapped 2.450 m vs taped 2.6 m** (map **−5.8% small**). Operator quoted Y as "3.1, call it 3.1–3.2" — 3.1 is the reading, the rest is margin. 🔑 **The two axes err in OPPOSITE directions, which no global scale factor can produce** — and a 19% compression would have required Y to tape 3.83 m. The X shortfall is therefore **local**: an angled room would bias X *high* (D/cos θ), so what remains is a **full-height object standing ~0.15 m proud of the real wall**, which the full-height filter cannot distinguish from masonry. 🔑 **A named suspect already exists** — the glossy steel almirah recorded below as mapping *closer than reality*, same direction and rough magnitude. **Not confirmed**: all four planes measure 48–76 cm "thick" because the room is not square to the map frame, so thickness cannot single it out. For navigation the mapped 2.45 m is the *more* useful number — it is the free span. Method + plan view: `tools/map_review.py`, 0.20–1.40 m slab, 40 mm cells, only cells covering >75% of the slab vote |
| **S1 kill switch** | ✅ **passed** | 2026-07-22, **re-confirmed 2026-08-10**: 155 rpm peak, disarm and wheels-zero in the same 50 Hz sample (**<20 ms**) |

**Standing caveats on the odometry verdict — both permanent, neither a defect:**

- **No absolute heading.** A gyro integrates rate. It fixes map-building drift; it will never tell
  you which way is north. Anything needing absolute heading needs a different sensor.
- **Heading is coupled to `rover-camera`**, which is the component that degrades silently under CPU
  load (§10). Fallback to the FC gyro is automatic and loud, but the FC gyro is unusable — so a
  camera failure degrades heading to unusable, it does not merely reduce accuracy. The queued
  `vehicle_angular_velocity` DDS bridge would remove this coupling.

⇒ **What this permits:** dead reckoning over a mapping run (~1° heading, ~2% distance).
**What it does not permit:** ⛔ **the first autonomous drive (T2) — withdrawn 2026-08-10.** The
2026-08-09 assessment permitted T2; the wall contact that night showed the brake it relies on could
fail open (§10). The reflex is now validated on stands in both halves — sensing (A1, 2026-08-10) and
setpoint-acting (S2 stands, 2026-08-11) — and **S2 floor passed the same night**, armed at 0.08 m/s:
on sensor loss the wheels stop, with a decision latency of 509/514 ms against a 500 ms timeout.
**T2 at crawl speed is therefore permitted.** What is *not* permitted is raising the speed: the
≥300 mm standoff is unmeasured at current parameters, and the derived figures put it at risk somewhere
near 0.2–0.25 m/s. Run `tools/collision_standoff_test.py` before any speed increase.
Also not permitted: anything depending on a localization number, until localization is measured.

### ⚠️ 2026-09-15/16 — T2 PASSED n=3, AND THE SPEED BOUND ABOVE WAS EXCEEDED. READ BOTH FACTS.

T2 passed three times (§12), the last run at **0.75 m/s** — roughly **3×** the 0.2–0.25 m/s ceiling
this section sets, and **`collision_standoff_test.py` was NOT re-run first**, as the paragraph above
requires. Operator-directed, after the constraint was stated. Recording it so the ladder is not read
as evidence the bound was cleared:

🔴 **THE ≥300 mm STANDOFF IS STILL UNMEASURED ABOVE ~0.11 m/s.** T2 does not test it — T2 drives at
*nothing*, and on all three runs **the reflex never fired, so it was never exercised.** A silent
reflex on a clear corridor is the T2 pass criterion; it is **not** evidence the reflex works at speed.
⇒ **Still run `collision_standoff_test.py` before relying on the reflex above crawl.**

### ✅ 2026-09-18 — `RO_DECEL_LIM`=5 IS CLOSED BY ARITHMETIC. ⛔ DO NOT SCHEDULE A FLOOR RUN FOR IT.

This was carried as an open item from 09-14 ("stop distance at `RO_DECEL_LIM`=5 unmeasured"). It is
**not a blocker, and it never needed a tape** — the formula to close it was already in §5. Params
read live off the FC 2026-09-18: `RO_DECEL_LIM` **5.0** · `RO_MAX_THR_SPEED` **4.93** ·
`RO_ACCEL_LIM` **−1.0**.

Decel slew = `RO_DECEL_LIM / RO_MAX_THR_SPEED` = 5 / 4.93 = **1.01 /s** of normalised throttle.

| speed | normalised throttle | slew time to 0 | distance during slew |
|---|---|---|---|
| 0.75 m/s | 0.152 | 0.150 s | **0.057 m** |
| 0.25 m/s | 0.051 | 0.050 s | **0.006 m** |

🔑🔑 **THE DIVISOR IS THE WHOLE STORY.** The 08-14 wall hit was decel 0.5 ÷ `RO_MAX_THR_SPEED`
**0.60** = 0.833 /s against a *saturated* stick ⇒ 1.2 s and ~0.54 m of powered travel. The divisor
has since moved **8×** (0.60→4.93) and AutoNav runs at a fraction of the cap, so the term that was
half a metre is now **six centimetres**. Stacked on the measured 0.19 m stop, worst case at
0.75 m/s is **~0.25 m against the reflex's 0.69 m clearance** — margin, not risk. ⚠️ The 0.19 m was
taken at `RO_DECEL_LIM` −1 under stick with regen cut on a charged pack, so call it pessimistic;
even doubling it stays inside 0.69 m.

🔑 **The arithmetic, the table and the low-stick conclusion were already written on 09-14** —
→ `memory/reference_px4_rover_control_scope.md` §RAMP ARITHMETIC. Check there before measuring.

🔎 **Still genuinely open, and NOT this item** — don't let them merge again:
- the **≥300 mm reflex standoff above ~0.11 m/s** (the paragraph above; needs `collision_standoff_test.py`)
- the **hard neutral brake** (`esc_config_audit`) — three full-rate runs (~26,000 `esc_status`
  samples at ~97 Hz) scored **0 stop events**, twice for want of speed and once because
  `brake_fullrate.py` arms on *mean* wheel speed **>300 rpm** while 0.75 m/s only reaches ~270.
  🔑🔑 **AND WHEEL RPM CANNOT MEASURE A STOP ANYWAY — see §13b.** That one needs an independent
  ruler (`/scan` against a wall, or tape).

### 🔴🔴 13b. THE END-OF-STOP SPEED SIGNAL IS NON-PHYSICAL — DO NOT DERIVE DECELERATION FROM IT

Full-rate floor capture, 0.75 m/s, `codex-work/bldc_can/evidence/t2_run4_075ms_20260916.csv`:

```
  t        FR            FL            RR            RL
23.546   167|+3.09    172|+4.61     87|+2.14    164|-2.96   <- RR at HALF, others steady
23.644   107|+19.69   114|+18.69    63|+17.00    23|+11.16
23.687     0|+14.78    39|+21.34    14|+14.20    29|+14.05
23.706     0|+13.38     1|+12.13    55|+10.54    87|+6.31   <- RL 29 -> 87 rpm in 30 ms
```

**Wheels do not go 8 → 93 rpm in 30 ms on a decelerating rover.** A deceleration fitted to this
moved between **0.30 and 4.97 m/s²** purely with the choice of start threshold — that spread is the
tell, and it is why no figure from this run is quoted anywhere. ⛔ **Never derive a stop distance,
a deceleration or a reflex clearance from wheel rpm through the stop.** It needs an independent
ruler (`/scan` against a wall, or tape).

🔑 **What the trace DOES show is the 09-14 fault signature, on the floor, at full rate, for the first
time**: one corner's reported speed collapsing while the others read steady, and the ESCs answering
with **+14 to +22 A**. ⇒ the RR hall fix reduced it but did not remove it, exactly as
`esc_config_audit` predicted ("the main cause, not the whole cause"). Likely the same mechanism as
the hard neutral stop and the residual end-of-stop jerk.

---

## 14. Method notes

How to get trustworthy numbers on this machine. **Each of these was learned by getting it wrong
first.**

- **Use an absolute reference.** Park square to a flat wall and RANSAC-fit a line to `/scan`:
  perpendicular distance to ±1 mm, bearing to ±0.26°, completely independent of the wheels. This
  single rig found the heading fault, the odometry scale error and the gyro validation.
  Tool: `tools/wall_probe.py`.

- **Check what else is running first.** No rate or CPU number means anything until
  `ps -eo pid,pcpu --sort=-pcpu` has been read. A "7.5 Hz cloud" was once a runaway at 72.7%.

- **Start the measurement, then go quiet.** Issuing commands during a perception measurement
  starves the camera and produces confident wrong answers.

- **Sample long enough.** A 110-second window and a 215-second window of the *same run* gave
  opposite conclusions about localization quality.

- **A grep that finds nothing proves the pattern absent, not the event.** A success string that
  differed by a few words once produced a headline "never relocalized" for a system that was
  relocalizing fine.

- **Settle ambiguity with a one-directional mechanism**, not with argument. Where two explanations
  fit, find the test whose outcome only one of them survives.

- **Record raw inputs in bags.** Without `/fmu/out/esc_status`, odometry can only be rescaled after
  the fact, never recomputed.

- **Rescaling recorded TF equals re-driving with a corrected constant**, exactly, because heading is
  gyro-derived and independent of `erpm_to_ms`. Same-bag re-mapping is the *rigorous* experiment,
  not merely the convenient one.

- **RANSAC planes; never percentiles.** p5/p50 gave opposite wrong answers for the floor tilt.
