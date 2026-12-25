# Vind-Roz documentation — start here

🎯 **[`autonav_goal.md`](autonav_goal.md) — the operator's AutoNav goal, 2026-11-10 (authoritative).** What AutoNav is and is not, the architecture decisions, and the order of work. Where another document disagrees, that one wins.
> 🔄 **Order revisited since:** 12-12 (operator) testing is **outdoor**, safety first — the order table is at the top of `todos.md`; 12-21 the first AutoNav milestone is the **motion-free GPS/QGC/Nav2 route preview** (GPS-first, terrain-aware, saved-map navigation later) — contract `~/pxlabs_docs/codex/REVIEW_CLOSEOUT_2026-12-21.md` §4, status in the preview row below. The goal text itself is unchanged.

**Two entry points cover most questions. Go deeper only when they point you there.**

| | Document | Answers |
|---|---|---|
| 📐 | **[`autonav_reference.md`](autonav_reference.md)** | *What is true, and why.* Goal · the four questions · platform + CPU budget · geometry · **calibrated constants with their methods (§5)** · odometry and heading · motion envelope · perception · mapping · known faults · **inviolable rules (§11)** · test ladder · method notes |
| 📕 | **[`setup_manual.md`](setup_manual.md)** | *What to do.* **§C6c `rover_nav_manager` (map-frame nav commands, keep-plan, start guard, AutoNav stop test — 12-24, offline)** · FC firmware, calibration and the **parameter changelog (§A7)** · companion build · **node inventory (Part C)** · bring-up and verification · **arming into AutoNav (§D6)** · routine operations · what is still to be written (Part F) |

🧰 **[`../TOOLS.md`](../TOOLS.md) — every script in `tools/` with its safety class (read-only · params · MOTION), host and usage.** ESC/companion tools: `codex-work/TOOLS.md`.

**Read §5 before trusting any constant. Read §11 before designing any behaviour. Read Part C before
touching a node. Read Part E before running a procedure.**

## Deeper single topics

Kept separate because they hold derivations and raw data the summaries cannot carry.

| Document | Uniquely holds |
|---|---|
| [`rover_geometry.md`](rover_geometry.md) | **The authority on every dimension** and the Gemini mount, with how each was measured |
| [`rover_yaw_response.md`](rover_yaw_response.md) | The full yaw derivation — response tables, the deadband analysis, why each parameter moved |
| [`px4_param_audit.md`](px4_param_audit.md) | **Full PX4 parameter audit (2026-08-14)** — every value as read off the vehicle, what is verified correct, findings P1–P9 with derivations, and a dated change log. ⚠️ **The canonical *changelog* remains `setup_manual.md` §A7**; this file carries the audit and reasoning |
| 🔗 *`rc_configuration.md`* — **NOT IN THIS REPO** | **Moved to `codex-work` (Companion_Computer_Pxlabs), repo root**, 2026-09-04, with `px4_vesc_dronecan_implementation.md` (now `codex-work/archive/`). RC input + UAVCAN ESC output as read off the FC, and ⛔ **why `UAVCAN_EC_MIN/MAX` are 110/8082 and must not be "tidied" back to 10/8191**. ⚠️ `setup_manual.md` §A7 (below) remains the canonical param changelog and stays here |
| [`vision_streaming.md`](vision_streaming.md) | The FPV video fault record — the CPU-starvation latch and the camera wedge |
| [`autonomy_plan.md`](autonomy_plan.md) | Operating modes M0–M4 and the autonomy-level appendices |
| [`rover_autonav_requirements.md`](rover_autonav_requirements.md) | The AutoNav requirements set |
| [`deployment_site_scope.md`](deployment_site_scope.md) | **Where the rover actually deploys** — the product is Case B (mission on a pre-built map) and the venue is a bounded *site*: yard or manufacturing unit, GPS optional. Records what the venue makes worse (negative obstacles, side-approaching vehicles, scale, featureless scenes). **Additive: changes no goal or feature list** |
| [`px4_companion_interface.md`](px4_companion_interface.md) | **PX4 ↔ companion interface for an outdoor QGC mission** — what PX4 already provides, what it does not, the QGC→PX4→wheels chain, and every bridged topic the companion reads or publishes, cited to the flashed firmware `a52c38b07d`. **Additive: changes no goal or ladder** |
| [`roz_nav2_compute_node.md`](roz_nav2_compute_node.md) | **The second Pi 5, `ROZ-NAV2` (10.10.10.11), 2026-11-28** — runs the Gemini depth camera, scans and Nav2, while the companion keeps every FC-facing link. Responsibility split, clone de-duplication, the linger/USB-current/time configuration, the power verification, bring-up order and the open items. **Supersedes the "2nd Pi = telemetry + WFB only" line in `autonav_goal.md`** |
| [`indoor_mapping_plan.md`](indoor_mapping_plan.md) | The indoor mapping plan and its measured costs |
| 🔗 *Route preview (motion-free GPS/QGC/Nav2)* — **handoff NOT IN THIS REPO** | First AutoNav milestone, started 2026-12-21. Config `src/rover_nav2/config/nav2_preview.yaml` (planner-only, `map` frame, unknown kept unknown, Smac DUBIN r 0.30 = `mode.hpp` `kMinTurnRadius`), launch `nav2_preview.launch.py`, fixture `tools/preview_fixture_check.py` (`7492fad`). Contract, test results, Codex review and next steps: **`~/pxlabs_docs/codex/PREVIEW_NAV2_HANDOFF_2026-12-21.md`** |
| [`rover_autonav_collision_stop.md`](rover_autonav_collision_stop.md) | Reflex design rationale and its floor validation. ⚠️ its arming workflow is now in `setup_manual.md` §D6, and **its claim that the ch8 kill is proven in AutoNav contradicts every other record — see the flag in §D6** |

[`archive/`](archive/) holds superseded documents, each with a note saying what replaced it.

## Conventions

- ✅ verified on this vehicle · ⚠️ recorded but not re-verified · 📋 standard procedure, **not yet
  performed here** · 🔴 do not violate · 🚁 shared with the drone, revert before flight
- **Every number should carry the method that produced it.** A value without one is an assumption
  awaiting a test — say so rather than implying it is measured.
