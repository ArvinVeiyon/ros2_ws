# AutoNav goal — operator direction, 2026-11-10 (authoritative)

> This is the operator's statement of what AutoNav is for, what it is not, the architecture
> decisions, and the order of work. Where another document disagrees, this one wins and the other
> is to be corrected. The M0–M4 / L0–L5 / R1–R7 ladders in [`autonomy_plan.md`](autonomy_plan.md)
> and [`rover_autonav_requirements.md`](rover_autonav_requirements.md) keep their numbering.
> All existing rules stay in force: no parameter write without an explicit yes, describe before
> executing.

## The goal

The operator points to a place on a map. The rover finds a path its chassis can actually drive,
judged from terrain seen by the depth camera, follows it while avoiding obstacles, and knows its
position with or without GPS, indoors or outdoors. It stops and reports if blocked, lost or
unhealthy. No one holds the RC stick.

## AutoNav is

- Point-and-go ahead with obstacle avoidance, no map (**M2**).
- Go to a named place / patrol on a saved map (**M3**).
- Terrain-aware path choice: the **drivable** path, not the shortest. Slope, step, roughness, drops.
- Position without GPS; GPS is an aid when present.
- Health monitor, return to base, blocked/lost behaviour.

## AutoNav is not (for now)

- Exploring or mapping unknown places unattended.
- Person/object detection (a later layer, Hailo then).
- A certified safety system for working around people.
- RC driving with collision stop (that is the safety floor only).

## Architecture decisions

- **QGC / G-Control is UI only:** map view, click goal, status. The companion plans and executes
  (Nav2). PX4 drives.
- **Gemini 336L, centre-mounted, forward 92°:** terrain, obstacles ahead, visual localization.
- **The rover moves forward; areas it has passed are remembered** in the rolling map for turns and
  skids. Unknown cells = blocked. Look before turning.
- **A 2D 360° lidar will be added soon** (RPLIDAR C1 or D500 / STL-19P, whichever is bought):
  side/rear obstacles, 360° collision stop, localization aid. The camera stays primary for terrain.
- **A second Pi will be added for telemetry + WFB-NG only.** This Pi keeps autonomy.
  > ⚠️ **Superseded by operator decision 2026-11-28:** the second Pi (`ROZ-NAV2`) runs the depth
  > camera, scans and Nav2, and the companion keeps every FC-facing link and WFB-NG. See
  > [`roz_nav2_compute_node.md`](roz_nav2_compute_node.md). The line above is kept as the 11-10 direction.

## Facts corrected by this direction

| # | Fact | Status |
|---|---|---|
| 1 | **Geometry closed.** The frame rebuild did not change geometry. Footprint 0.73 × 0.450 m, track and wheelbase stand. No re-tape. `ObstacleFootprint` 32.0 and T3 stand. | ✅ Recorded 2026-11-11. Every "re-tape before trusting" note is withdrawn. |
| 2 | **Pi 5 V rail fixed.** Supply is now a TI-based synchronous DC-DC converter (not the XL4015), set to 5.2 V. Verify once after reboot; if it passes, lift the "no armed autonomy" hold. | 🔴 **Verification FAILED 2026-11-11 01:05 — hold stays.** See below. |
| 3 | **STL-19** was given to a separate Ackermann rover project run by another person. It is not on the drone and not available here. | ✅ Recorded 2026-11-11. |

### Fact 2 — verification record, 2026-11-11 01:05 (boot of 2026-11-10 23:37)

Pass criteria from the direction: mean ≈ 5.1 V, no dips below 4.80 V, `get_throttled` = `0x0`.

| Measure (`ext5v-report 60`) | Required | Measured |
|---|---|---|
| Mean | ≈ 5.1 V | **4.915 V** |
| Max | — | 5.055 V |
| Dips below 4.80 V | 0 | **223** |
| Dips below 4.90 V | — | 568 |
| Lowest row seen | — | 4.698 V |
| `vcgencmd get_throttled` | `0x0` | **`0x50000`** (`0x50005` live at 01:05:08) |
| Kernel "Undervoltage detected" this boot | 0 | **142** |

Not closed. The numbers look like the old supply (mean 4.94 V on 11-05), so the first thing to
confirm is that the new converter is the one actually feeding the Pi and where its 5.2 V is being
lost. ⚠️ The window included RC driving with all four ESCs on USB.

## Order of work

1. Finish 350 W motor tuning (including the rear wheels).
2. Yaw re-check in Manual; resolve heading.
3. `PreferForward` spin guard back in `nav2_forward_flat.yaml`.
4. Session B standoff ladder, then T4, T5 ⇒ **M2 done**.
5. Desk, in parallel: relocalization 0/20 diagnosis.
6. Fit the lidar: Nav2 obstacle source, then reflex, then localization. One change at a time.
7. Wire `/scan_3d` into the planner (G4), then height map + traversability cost *(→ 12-12: `ground_hazard`, now step 4)*. Test course:
   ramp, kerb, hole.
8. Visual odometry for no-GPS outdoor; GPS as aid. *(→ 12-12: parked; GPS pulled forward)*
9. M3 mapped patrol + health monitor + return to base.
10. QGC map view and click-to-go.

Live status of each step is tracked in the memory `todos.md`, section "AUTONAV GOAL — ORDER OF WORK".

> ⚠️ **Order revised by the operator on 2026-12-12 — see the next section.** The list above is kept as the 11-10 direction.

## Revision 2026-12-12 — testing moves outdoors; order of work revisited

Operator: *"we test outdoor mostly, no more indoor, due to safety concern."* The goal and the
IS / IS NOT lists above are unchanged. Whether the product venue also changes is not yet stated.

Every pending item was checked against the goal. New order:

1. **Outdoor safety basics** (O5 pulled forward): RC range, speed cap, kill switch (ch12) at range,
   test-area boundary, and the failsafe decisions (N5) — RC loss does not disarm today (`NAV_RCL_ACT` = 1).
2. **Standoff at Nav2 speed (0.35 m/s) + formal kill-switch test (S1)** — one session.
3. **Yaw re-check in Manual on the outdoor surface**, with one dry pivot (replaces old steps 1–2).
4. **Ground hazards into Nav2** — `ground_hazard` package (steps, holes, slopes, rough ground,
   remembered in the odom frame); add slope against gravity. Replaces old step 7.
5. **T4 (blocked ⇒ stop and report, because of the no-pivot guard) and T5** ⇒ M2 done.
6. **Reflex corridor-validity gate (N8)** and the **companion-crash test (N6)**.
7. **GPS as the outdoor position aid** (O2 pulled forward) — first confirm a GPS is fitted to the rover.
8. **360° lidar** (D500): Nav2 source → reflex → localization.
9. **Health monitor, waypoints, return to base (ours, through Nav2), blocked/lost handling,
   registration watchdog** ⇒ M3.
10. **QGC map view and click-to-go.**

Desk, in parallel and lower than before: relocalization on a saved map (0/20).

Smaller: motor tuning reduced to one pivot check; `PreferForward` dropped (the no-pivot guard in
`autonav_mode` does the job); CPU budget checked per Pi. Turning on the spot stays blocked until the
lidar and the ground map can show the turning circle clear.

Dropped or parked: the reflex commanding a brake (VESC firmware), the ESC zero-dropout figure, the
second coast run, T1 re-examination, the FC heading fault for the rover (a drone issue),
`vehicle_angular_velocity` over DDS, odometry CPU profiling, the deck crop (already done), visual
odometry (old step 8), and outdoor lidar SLAM / GPS waypoint Nav2 (O3, O4) until M3.

## Revision 2026-12-25 — maps made from G-Control alone; indoor finished first, one design for both

Operator:

- *"I will not ask you for every map creation, all are done from QGC, for any location."* Making a map must need **no
  Claude, no terminal and no tape measure**. This is the measure of "done" for the mapping work.
- *The main purpose is outdoor navigation with path finding, driving itself without human intervention, along with GPS.*
  *"Satisfy both but solve current indoor"*: one design for both, indoor finished first.
- The operator selects **indoor or outdoor** before each mission. No automatic switching for now.
- Ordinary furniture, doors and narrow gaps are the planner's and the sensors' job, not questions for the operator. Only
  what the sensors can't see (glass) is asked, once per map.

**Map creation: what the operator can do alone today, and what is missing**

| Step | Today | Missing |
|---|---|---|
| Record a drive | ✅ G-Control | — |
| Build the map | ✅ G-Control, a separate press · **12-25 12:00:** Terra's side builds by itself after Stop (`record-start --purpose map`, `map-create`) is live | WSL's screen; first real recording |
| See the map | ✅ G-Control | — |
| See the rover live on it | ✅ starts by itself at power-on, remembers its last place (12-25) | first use of "Terra is here" (`loc-here`) |
| Remove false obstacles | ✅ automatic step of `map-create` (12-25, tried on one house: body shrunk 8 cm, one pass) | a second place |
| Mark glass / no-go zones | ❌ by Claude | `zones-get` / `zones-put` live 12-25 12:30; WSL's drawing screen is ready |
| Prove the map finds its position | ❌ by Claude (`map_eval.sh`) | live 12-25 13:05; since 12-25 13:55 OPTIONAL, it only warns (operator) |
| Accept the map | ❌ | `map-accept` live 12-25 12:30; first use from G-Control |

**Acceptance test:** the operator maps a place never mapped before, from G-Control only, and ends with an accepted map.

**Order:** (1) the automatic map job and zone drawing → (2) cleaned doorway + zones on the current map → (3) wheels-up stop
test → (4) stopping distance and a slow AutoNav drive in the large room (closed door, cardboard box) → (5) outdoor:
trusted heading, boundary, GPS goals, roads.

**Status 12-25 noon:** (1) map job, zones and accept live; test-drive judging live 13:05; WSL's screens and the first real drive to do · AutoNav Start checks
(`epoch`, `sha256`) installed 12:16 · AutoNav stays NO-GO until (3).

## Revision 2026-12-26 — state before the first goal from G-Control

**The goal now:** the first self-driven AutoNav goal from G-Control on the accepted map `Trial_House`, large room. Nothing extra is built before it (operator).
The operator starts every drive; no script drives the rover.

| Item | State 2026-12-26 |
|---|---|
| Speed guard, bridge checks, floor confirmation, disarm guard, 0.15 m/s | ✅ installed on both Pis (`9b3d741`); simulator runs passed |
| Position drop-outs, lidar USB port and restart | ✅ installed on ROZ-NAV2; 10 min standing without a loss; ⬜ not shown while driving |
| Lidar or Gemini lost while driving | simulator: stops in about 0.6 s and 0.18 m |
| Armed in AutoNav without Start | ✅ 25 s, wheels 0 rpm (01:04, before the present install); ⬜ again, combined with the first stop drive |
| Stop drives: RC kill switch, RC to Manual, Stop in G-Control | ⬜ each ≤ 1.0 s and ≤ 0.30 m, still for 3 s |
| First goal 1 m, then 2 m | ⬜ |
| ESC time-out 300 ms, 2 A | set, not proven; operator: no CAN interruption test, watch the ESCs over CAN and PX4's errors. Codex has not given its GO for stop drives |
| ESC motor current limit | 30 A on all four since 14:53 (was 25 A); ⬜ not driven yet |

**Gemini for holes, steps, low and high obstacles (operator's wish; indoor first, later outdoor):** step 1, code and simulator, is done on branch `map-create`
(`161ac7b`): hole, low box, table, kerb and backing past a hole pass. ⛔ NOT installed. Next, after the first goals: live, only watching → into the planner →
Codex and the operator's yes → indoor drives → outdoor.

Size of the rover: [`rover_geometry.md`](rover_geometry.md) §1. Steps and stop rules: [`setup_manual.md`](setup_manual.md) §C10.3.
