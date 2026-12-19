# Rover AutoNav — Reflex Collision-Stop & Arming Workflow

> **Dimensions and camera-mount geometry live in [`rover_geometry.md`](rover_geometry.md)** —
> `front_overhang`, the corridor half-width and the plate width all come from there.

Date: 2026-07-23 | Status: **implemented + validated on floor** | Owner: roz
Relates to: `rover_autonav_requirements.md` (R3 safety envelope, R5 watchdog), autonomy roadmap **phase 2 (collision stop)**

## 1. Why

The `autonav_mode` executor was a pure `/cmd_vel` → rover-setpoint passthrough: whatever velocity it
was handed, it drove, with **no awareness of obstacles**. During the first armed floor test (2026-07-22)
the rover drove toward a wall on a canned forward command and had to be stopped with the RC kill switch.
Full obstacle avoidance / path planning / rerouting is **Nav2 + slam_toolbox (L5)** and is not yet running.
This reflex is the **safety floor** that must exist regardless: it *stops* for an obstacle it can see; it
does not yet *route around* it.

## 2. Where it lives — and why there

The reflex is implemented **inside the executor** (`autonav_mode/include/autonav_mode/mode.hpp`), at the
single funnel every velocity command passes through on its way to the motors. Consequently it applies to
**anything** that publishes `/cmd_vel` — the L2 test script, Nav2 later, a joystick — none can bypass it.
An interposer node on the `/cmd_vel` topic could be routed around; a clamp in `updateSetpoint()` cannot.

```
/cmd_vel ─┐
          ├─► autonav_mode::updateSetpoint()
/scan ────┘        │  if commanded forward AND obstacle in front cone < stop_distance → speed = 0
                   ▼
             RoverSpeedRateSetpoint → FMU → VESCs
```

## 3. Behaviour

- Subscribes `/scan` (`sensor_msgs/LaserScan`, `SensorDataQoS`) alongside `/cmd_vel`.
- Each scan, computes the **nearest valid return in a ±20° forward cone** (`sector_half_angle`).
- **Distances are CLEARANCE AT THE FRONT BUMPER, not raw `/scan` range.** `/scan` originates at
  `camera_link`, which sits `front_overhang` behind the front plate tip, so the raw range has the
  overhang subtracted before any comparison. `front_overhang` was **measured 0.337 m** on 2026-07-28
  (rover parked square against a flat wall, zero gap: 178 consecutive scans, min == max == 0.337 m);
  it agrees with the 0.345 m `base_link`→plate-tip figure in the requirements doc to within 8 mm.
  **Re-measure the same way after any camera remount.**
  🔴 **2026-12-19: the camera was remounted at the FRONT EDGE (lens x 0.331, `rover_geometry.md` §2) ⇒ 0.337 is STALE**, nominal now ~0.038 m to the nudge bar. Until `mode.hpp` is rebuilt the reflex treats obstacles as ~0.30 m closer (stops at ~0.65 m real clearance — early, the safe direction). ⛔ The zero-gap method cannot be repeated (a touching wall is inside the 0.300 m depth min) — re-measure at a taped distance.
- In `updateSetpoint()`, the block decision is evaluated **every tick** (not only when driving forward),
  so the hysteresis state tracks reality continuously. When blocked:
  - forward (`speed > 0`) is clamped to **0**;
  - **yaw is CAPPED to `blocked_yaw_rate`** (0.30 rad/s), not freed — enough authority to rotate away,
    not enough to lunge;
  - **reverse always passes through**, so the vehicle can back off.
- **Hysteresis:** blocks at `stop_distance` (0.35 m at the bumper), releases only past `clear_distance`
  (0.50 m at the bumper) — no chatter at the threshold.

> **Why yaw is capped (2026-07-28 wall contact).** Yaw used to pass through untouched. A skid-steer
> "spin" with unequal left/right wheel speeds **translates** — the baseline yaw leg ran 760–1065 ERPM
> with ~40% L/R asymmetry — so an ungated yaw command drove the rover into a wall the forward brake
> could see perfectly well and had no authority over. Compounding it, the thresholds were then measured
> at the *camera*: 0.60 m of raw range was only ~0.26 m of real bumper clearance.
- **Fail-safe, part 1 — STALE scan:** if `/scan` is stale/absent for longer than `scan_timeout`
  (0.5 s), forward is blocked when `require_scan=true`.
- **Fail-safe, part 2 — BLIND scan** *(added 2026-08-10)*: if a scan arrives on time but carries
  fewer than `min_valid_fraction` (0.35) valid rays across the **whole** scan, forward is blocked
  exactly as if it were stale.

> 🔴 **"No blind driving if perception dies" was WRONG until 2026-08-10, and the rover hit a wall
> proving it.** The stale check above covers a scan that stops *arriving*. It did not cover one that
> arrives **empty**: zero valid rays in the corridor gave `min_x = inf` ⇒ clearance `inf` ⇒
> "farther than `clear_distance`" ⇒ **unblocked**. With `scan_fresh=yes` throughout, the reflex
> ratcheted forward through alternating glimpses —
> `BLOCK 0.35 → clear inf → BLOCK 0.11 → clear 0.38 → BLOCK 0.26 → clear inf → BLOCK 0.08` —
> ~0.3 m closer each cycle, until contact. The threshold was never wrong; it blocked at exactly
> 0.35 m **whenever it could see**.
>
> The gate is evaluated **before** the clearance test, so a blind frame can never release a block
> earned by the last frame that could see. Health is counted over the whole scan, not the corridor,
> because a genuinely empty room also returns nothing ahead.
>
> **Recognition cue:** `collision-diag: BLOCK forward (BLIND) (scan_fresh=yes valid=NN% ...)`.
> Healthy is **87.5%** whole-scan (560/640) on this camera; **blind is 0.1–8.2%, MEASURED 2026-08-10**
> — not 0, as previously assumed.
>
> ✅ **VALIDATED 2026-08-10 (sensing).** Occlusion test on stands, two 18 s covers: whole-scan
> validity 87.5% → **0.1–8.2%**, the gate blocked continuously through both, and recovered to `clear`
> within **≤0.5 s** in each direction. The run **reproduced the ratchet** — while blind the corridor
> reported `0.52 → 0.34 → 0.78 → inf → 0.62 → inf → 2.63`, every one of which the ungated logic would
> have taken as clearance.
>
> ✅ **ACTING PATH VALIDATED 2026-08-11 (S2 stands, `tools/s2_stands_test.py`).** AutoNav engaged
> **disarmed**, steady 0.15 m/s forward commanded, two covers of the lens. Through 27 s of clear vision
> the emitted setpoint sat at **0.150** — the baseline that makes the result readable — and under both
> covers it went to **0.000** with validity at **0.0–3.8%**: 30 consecutive blocked samples, **zero
> leakage**, recovery inside one sample (**≤1 s** at this run's resolution) both times.
> This required `activateEvenWhileDisarmed(true)` on the mode; without it a disarmed mode switch sets
> `nav_state` 23 while `updateSetpoint()` is never called, and the silent setpoint topic reads exactly
> like a reflex that held. See §5.
>
> ✅ **THE WHEELS STOP TOO — S2 FLOOR PASSED 2026-08-11** (armed, floor, 0.08 m/s, 3 runs,
> `tools/s2_sensor_loss_test.py`). `/scan` was killed mid-drive; the rover stopped itself every time.
> **Decision latency — last scan → emitted setpoint zero — was 509 and 514 ms** against a 500 ms
> `scan_timeout`: ~10 ms of overhead, measured twice on an independent channel.
>
> 🔑 **Do not quote "last scan → wheels stopped" (1000–1078 ms) as the reflex's latency.** That interval
> is two different phenomena: the reflex **deciding** (509/514 ms, 5 ms spread — deterministic) and the
> wheels **coasting** (569/486 ms, 83 ms spread — mechanical, 16× more variable). They have **opposite
> fixes**: a slow decision means `scan_timeout` or the update rate; a slow coast means a speed limit or
> braking. The first S2 run reported only the combined figure and was wrongly graded `SLOW`.
>
> ✅ **STANDOFF MEASURED 2026-08-11 — 0.315 m vs 0.300 m required**, `tools/collision_standoff_test.py`,
> n=1. Fired at **0.347 m** against a `stop_distance` of 0.35 — the trigger lands within **3 mm** of where
> it claims to. What eats the margin is the **coast** (0.034 m), and coast scales with speed, so standoff
> is a **speed** problem rather than a threshold problem. **Full detail, caveats and the two open risks
> that came out of it: §6.**
> Full record: `autonav_reference.md` §8, §10, §13.
- **Directional:** obstacles outside the ±20° cone are ignored (e.g. an object at −37° during testing was
  correctly not treated as ahead). Head-on walls fill the cone and are caught.

### Parameters (`collision.*`)

| Param | Default | Meaning |
|---|---|---|
| `collision.enabled` | `true` | master enable |
| `collision.stop_distance` | `0.35 m` | block forward closer than this — **at the bumper** (raw scan 0.69 m) |
| `collision.clear_distance` | `0.50 m` | release only past this — **at the bumper** (raw scan 0.84 m) |
| `collision.front_overhang` | `0.337 m` | scan origin → front bumper; measured, re-measure after a remount. 🔴 STALE since the 12-19 front remount (~0.038 m nominal) |
| `collision.blocked_yaw_rate` | `0.30 rad/s` | max \|yaw\| while blocked (cap, not cancel) |
| `collision.min_valid_fraction` | `0.35` | **perception-health gate**: fraction of the WHOLE scan that must carry a valid range before the clearance test runs at all. Healthy 0.875; **blind 0.001–0.082 measured 2026-08-10** (~4× margin). Below it, blocks like a stale scan |
| `collision.sector_half_angle` | `0.35 rad` (≈20°) | half-width of the forward cone |
| `collision.scan_timeout` | `0.5 s` | `/scan` older than this ⇒ perception stale |
| `collision.require_scan` | `true` | stale/absent scan ⇒ block forward (fail-safe) |

### Passive diagnostic

An always-on 5 Hz timer (`diagTick`) logs the block decision **edge-triggered** (only on
`clear ↔ BLOCK` transitions), *even while disarmed/inactive*. This is what makes on-stands validation
possible with no arming and no motion. Example: `collision-diag: BLOCK forward (scan_fresh=yes front=0.59m)`.

### Known limitation

The Orbbec reads returns closer than `range_min` (0.30 m) as invalid, and those are filtered out — an
obstacle pressed against the lens could read as "clear" **on the clearance test alone** — this is one
of the paths that produced the 2026-08-10 wall contact, and it is now covered by the perception-health
gate above, because an obstacle that close destroys returns across the scan.

⚠️ **Two stale figures corrected 2026-08-10:** `stop_distance` is **0.35 m** at the bumper (this text
said 0.60), and `/scan` carries **640 beams** as measured live (this text said 848). Re-measure rather
than trusting either number after a camera or pipeline change.

## 4. Arming workflow (important)

**AutoNav is a custom px4_ros2 external mode (nav_state 23) and cannot be armed directly via RC.**
Flipping the RC arm switch (ch5) arms into whatever the RC *mode* switch (ch6) asserts — which is
**Manual (nav_state 0)** — because an external mode has no RC switch slot. Arming in AutoNav via RC
therefore always lands in Manual, and the test correctly refuses to drive.

**Working path — arm in Manual, then software-switch to AutoNav:**
1. Operator arms via RC (ch5) with **throttle neutral** → armed in **Manual**.
2. Companion sends `DO_SET_MODE main=4 sub=11` → **AutoNav**. It **takes and holds** (the RC mode switch
   does not yank it back; verified with a 2 s hold check).
3. `onActivate` holds zero until `/cmd_vel` arrives; the run proceeds.

`tools/l2_test.py` implements this: it **tolerates an already-armed-in-Manual start** (wheels must be
stopped), skips the RC-arm wait, sends AutoNav, and verifies it holds before moving. It **never
software-arms** — the operator is always the arming authority. (Note: the operator cannot see the
script's live stdout, so "arm on cue" is unreliable; **arm-first is the intended flow**.)

### Safety interlocks around arming
- On stands, **AutoNav must not be armed with the EKF bridge running**: wheels-up + bridge +
  closed-loop = self-sustaining front/back limit cycle (only disarm stops it). Validate the brake
  **passively** on stands (diagnostic + `/scan`), and only arm on the **floor** where odometry is real.
- The RC **kill (ch8)** is the final authority and is proven to work armed inside AutoNav.

## 5. Validation (2026-07-22 / 23)

- **On stands, passive (no arm/motion):** front cone tracks a board 2.4→0.4 m and back; flips to BLOCK
  at <0.60 m, sustained while held, releases past 0.75 m; hysteresis band observed; stale-scan fail-safe
  observed; directional (off-axis object ignored).
- **On floor, armed (L2 PASS):** arm-in-Manual → AutoNav switch held; all 4 wheels responded to forward
  and yaw; watchdog zeroed motors on `/cmd_vel` stop; auto-disarm + Hold on exit.
- **Armed collision-stop, end-to-end:** during the armed run the rover drove toward a wall and the reflex
  fired — `collision-stop: forward blocked (front=0.59m)` — stopping forward ~0.59 m short of the wall.
  This is the actuator-path clamp firing while armed, on a real wall. **Proven.**

## 6. Standoff — the requirement no run has yet measured

`collision.stop_distance` is **0.35 m at the bumper**, chosen to leave the required **≥300 mm** of
standoff. Nothing on the current parameters has confirmed it. The 2026-07-22 armed wall test did stop
short of a wall, but it predates the correction of `stop_distance` to 0.35 at the bumper, so it
certifies the old geometry, not this one.

**What the S2 coast measurement implies.** Against a *visible* wall there is no 500 ms scan timeout —
the reflex fires within about one update tick — so the standoff is the trigger distance minus whatever
the coast eats. Using the measured coast time (~0.49–0.57 s):

| Speed | Coast distance ≈ ½·v·t | Standoff from 0.35 m | ≥0.30 m? |
|---|---|---|---|
| 0.08 m/s | ~0.02 m | ~0.33 m | ✅ |
| 0.15 m/s | ~0.04 m | ~0.31 m | ⚠️ marginal |
| 0.30 m/s | ~0.07 m | ~0.28 m | 🔴 fails |

⚠️ **These were DERIVED, not measured** — they assume coast *time* is independent of speed. **The first
run bore the model out**: at ~0.146 m/s actual, ½·v·t predicts 0.036 m of coast and 0.034 m was measured.

### Run 1 — 2026-08-11, `/scan`-only, passes by 15 mm

| Quantity | Value |
|---|---|
| Commanded speed | 0.060 m/s |
| **Actual speed** | **~0.146 m/s** (wall closed 1.543 m in ~10.6 s) |
| Bumper clearance at FIRE | **0.347 m** (vs `stop_distance` 0.35 — accurate to 3 mm) |
| Coast | 0.034 m |
| **Settled standoff** | **0.315 m** vs 0.300 required |

**The reflex triggers exactly where it claims to.** What eats the margin is the coast, and the coast is
set by speed — so standoff is a *speed* problem, not a threshold problem.

**Why `/scan` is accepted here without a tape.** The 0.315 m is a *derived* bumper clearance; the raw
camera-to-wall range was **0.652 m** (0.684 m at FIRE) — mid-range for the 336L, far from its 0.308 m
depth minimum — against a flat perpendicular wall, which is the target type depth cameras handle best.
The `front_overhang` 0.337 m it subtracts is itself measured, not assumed (rover square against a wall
at zero gap, 178 consecutive scans, `min == max`). Both terms are sound.

🔴 **Two caveats that remain, and neither is small:**

1. **15 mm of margin, n=1.** The pass is real but thin, and it was obtained at a speed the vehicle
   chose rather than one we set (see below). Do not read it as headroom.
2. **Speed commands are not honoured at crawl.** 0.060 m/s was commanded; ~0.146 m/s happened. There is
   an apparent floor near 0.12–0.15 m/s. **You cannot buy standoff margin by slowing down** until this
   is fixed — the request simply does not reach the wheels.
3. **`/odom` and `/scan` disagree by 17%** over this run (1.288 m vs 1.543 m) — **real, but NOT a scale
   error.** A tape across `house_map_v4` on 2026-08-12 agreed with the mapped long span to within a few percent
   (3.200 m mapped, 3.1 m taped, +3.2%) while the short axis erred the OTHER way (−5.8%) — opposite
   directions, which no global scale factor produces. That vindicates `erpm_to_ms = 0.003900` and rules
   out a global odometry scale fault. The earlier reading of this as a scale error is **withdrawn**. Whatever it is, is specific to
   that run — most likely its very low speed. The node's `deadband_erpm` is only 5.0 against wheels
   running 25–58, so the deadband is **not** the cause; that was checked.

`tools/collision_standoff_test.py` measures it directly: drives at a real wall with `/scan` healthy,
logs `/odom` so travel is **observed rather than inferred**, and reports bumper clearance at three
instants — reflex fire, wheels stopped, settled. It also prints a reminder to **tape-measure the final
gap and record both**: the `/scan` figure and the tape answer different questions, and a disagreement
between them is itself a finding about the depth sensor.

## 7. Not yet done

- **Run the standoff test above** — it gates every speed increase.
- Nav2 + slam_toolbox (L5): the actual routing / avoidance / rerouting brain.
- Yaw-gain tuning: armed yaw produced much higher wheel RPM (~700–850) than forward (~156) — see
  requirements R-tuning / memory todos #20.
- Consider widening the forward cone or adding side sectors once Nav2 costmaps are in.
