# ROZ-NAV2 — the perception + Nav2 compute node

| | |
|---|---|
| **Status** | ⚠️ Commissioned 2026-11-28 — perception verified, **Nav2 not yet closed-loop** (no TF from the companion, see §9) |
| **Host** | `ROZ-NAV2` · `10.10.10.11` · Raspberry Pi 5 Model B Rev 1.1 (8 GB) |
| **Decided by** | Operator, 2026-11-28 ("plan 1") |
| **Supersedes** | `autonav_goal.md` architecture line *"a second Pi will be added for telemetry + WFB-NG only"* |
| **Related** | `setup_manual.md` Part C (node inventory) · `autonav_reference.md` §6 (CPU budget) · `autonav_goal.md` |

Conventions as in [`README.md`](README.md): ✅ verified on this vehicle · ⚠️ recorded, not re-verified ·
📋 procedure not yet performed · 🔴 do not violate.

---

## 1. Purpose

The companion (`Vind-Roz`, `10.10.10.10`) was carrying flight-controller links, radio, odometry,
the depth camera, both scan converters and Nav2 on one Pi 5. The camera pipeline and Nav2 are the
two heaviest loads on it (`autonav_reference.md` §6). ROZ-NAV2 takes those two off the companion.

**Split of responsibilities:**

| Function | Companion `Vind-Roz` 10.10.10.10 | ROZ-NAV2 10.10.10.11 |
|---|---|---|
| MAVLink router (`ttyAMA0` ↔ FC TELEM2, GCS) | ✅ runs | ⛔ disabled |
| uXRCE-DDS agent (`ttyAMA4` ↔ FC TELEM3) | ✅ runs | ⛔ disabled |
| RC control node | ✅ runs | ⛔ disabled |
| WFB-NG radio | ✅ runs | ⛔ must be disabled (see §9, item 3) |
| Wheel odometry `rover-odometry` (`/odom`, TF `odom→base_link`) | ✅ runs | ⛔ must not run (see §9, item 2) |
| AutoNav external mode `rover-autonav-mode` | ✅ runs | ⛔ must not run (see §9, item 2) |
| Depth camera `rover-camera` (Gemini 336L) | ⛔ disabled | ✅ runs, enabled at boot |
| `rover-scan` (`/scan`) · `rover-scan-3d` (`/scan_3d`) | ⛔ disabled | ✅ run, enabled at boot |
| Nav2 `rover-nav2` | ⛔ stopped | ✅ runs, **manual start per run** |

The rule behind the split: **anything that talks to the flight controller stays on the
companion; anything that consumes the camera moves with the camera.** Only ROS 2 topics cross the
link, never a serial port.

```
           FC (PX4)
   TELEM2 │        │ TELEM3
  MAVLink │        │ uXRCE-DDS
   ┌──────┴────────┴──────────┐        eth0, direct cable        ┌──────────────────────────┐
   │ Vind-Roz  10.10.10.10    │◄────────── ROS 2 DDS ──────────►│ ROZ-NAV2  10.10.10.11    │
   │ mavlink-router · agent   │   /odom /tf /fmu/*  ──►          │ Gemini 336L (USB)        │
   │ odometry · autonav-mode  │          ◄── /scan /scan_3d      │ rover-scan · rover-scan-3d│
   │ WFB-NG · RC · chrony NTP │          ◄── /camera/gyro/*      │ Nav2 (flat config)       │
   └──────────────────────────┘          ◄── /cmd_vel (Nav2)     └──────────────────────────┘
```

---

## 2. Platform

| Item | Value | Method |
|---|---|---|
| Board | Raspberry Pi 5 Model B Rev 1.1, 7.8 GiB RAM | `/proc/device-tree/model`, `free` |
| OS / kernel | Ubuntu 24.04.1 LTS · `6.8.0-1048-raspi` | `/etc/os-release`, `uname -r` |
| ROS | Jazzy, default RMW (Fast DDS), domain 0 | service files, environment |
| Disk | 58 GB, 61 % used | `df -h /` |
| Workspace | `~/ros2_ws` at `9a33d8c`; `px4_msgs` `86d8239` and iflib `4a3370f` identical to the companion | `git log` both hosts |

---

## 3. Origin — de-duplicating a cloned image

ROZ-NAV2 was built from a straight clone of the companion's SD card. A clone shares hostname,
IP address and machine-id, and starts every companion service, including the ones that open
the flight-controller UARTs. Each of the following was corrected:

| Collision | Fix | ⚠️ Trap |
|---|---|---|
| Hostname `Vind-Roz` | `ROZ-NAV2` pinned in `/boot/firmware/user-data` (backup `.bak.20261128`) **and** `/etc/cloud/cloud.cfg.d/99-preserve-hostname.cfg` | 🔴 cloud-init reverts `hostnamectl` alone on the next reboot |
| IP `10.10.10.10` | eth0 static `10.10.10.11/24` in `/etc/netplan/60-eth0-recovery.yaml` | The 169.254.x link-local address changes with machine-id — never use it |
| machine-id | regenerated | DDS GUIDs and the journal derive from it |
| Companion services | mavlink.router, microxrce-agent, rc_control_node, rover-odometry, rover-autonav-mode, wifibroadcast disabled | Disabled ≠ cannot start — see §9 item 2 |
| `system_files_sync.timer` | disabled | 🔴 It would push the clone's system files into `codex-work` over the companion's |

---

## 4. Network and time

| Item | Configuration | Status |
|---|---|---|
| Link | Direct Ethernet cable, companion eth0 ↔ ROZ-NAV2 eth0, ~0.2 ms RTT | ✅ |
| Access | `ssh roz@10.10.10.11` (key-based). Sudo password: ask the operator — 🔴 never written to a file | ✅ |
| Time | ROZ-NAV2 has no internet. `systemd-timesyncd` drop-in `NTP=10.10.10.10`, `FallbackNTP=` empty. Companion chrony serves it via `/etc/chrony/conf.d/nav2-eth0.conf` (`allow 10.10.10.0/24`) | ✅ — the clone's clock was 7 weeks wrong before this |
| DDS discovery | Fast DDS default (multicast, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` on the companion), domain 0 both sides | ✅ — companion's odometry node received `/camera/gyro/sample` from ROZ-NAV2 on 2026-11-28 11:03 |

TF timestamps from both hosts are compared by Nav2, so the NTP link is a correctness item, not
housekeeping. 📋 Inter-host clock offset under load is not yet measured.

---

## 5. Configuration specific to ROZ-NAV2

### 5.1 Session linger — required on a headless node 🔴

```
loginctl enable-linger roz        # ✅ Linger=yes on ROZ-NAV2
```

**Why:** without linger, logind's `RemoveIPC` deletes the user's `/dev/shm` segments when the last
SSH session closes. Fast DDS uses those segments for same-host transport, so **local** subscribers
went to 0 Hz while the **remote** host, which uses UDP, still received 30 Hz. The fault depends on
whether someone is logged in, which makes it hard to see. ⚠️ The companion still has
`Linger=no`. It is safe there only while a session is open.

### 5.2 USB current limit

`usb_max_current_enable=1` in `/boot/firmware/config.txt` (backup `.bak.20261128`).
**Why:** under the default 600 mA USB budget the Gemini 336L reset-looped every ~2.9 s at stream
start (40 resets observed). The PSU reports `max_current 3000` because it has no USB-PD
negotiation, so the limit has to be lifted explicitly.

### 5.3 Camera profile

The `rover-camera` drop-in `10-point-cloud-decimation.conf` is at the **driving profile**:
color 640×360 @ 30, `depth_fps:=30`, point-cloud decimation 3, depth registration on. It was held
at `depth_fps:=15` during the power test and restored to 30 on 2026-11-28. Backup of the test
state: `~/10-point-cloud-decimation.conf.bak.20261128`.

### 5.4 Nav2 parameters

`rover-nav2` loads `NAV2_PARAMS=…/rover_nav2/config/nav2_forward_flat.yaml` on both hosts.
🔴 Armed runs use the **flat** file, never `nav2_forward.yaml` (voxel layer ⇒ max-rate spin).
🔴 DWB reads `use_sim_time` and critic `scale` at initialise: change the YAML and restart; a live
`param set` does nothing.

---

## 6. Power — verification 2026-11-28 (PSUs swapped on both Pis)

**Ruler:** PMIC ADC `vcgencmd pmic_read_adc EXT5V_V`, sampled every 0.5 s for 180 s, plus
`vcgencmd get_throttled`. The same ruler was used before and after the swap.

| ROZ-NAV2 condition | Old PSU (2026-11-28 a.m.) | New PSU | Verdict |
|---|---|---|---|
| Camera off | 5.16 V flat | 5.20–5.23 V flat | ✅ |
| Streaming, depth 15 fps | mean 5.07 · min **4.67** · 38/235 < 4.9 V | mean 5.148 · min 5.054 · **0/347** < 4.9 V | ✅ |
| Streaming, depth 30 fps | mean 5.03 · min **4.62** · `0x50000` from first stream | mean 5.147 · min 5.037 · **0/346** < 4.9 V | ✅ |
| `get_throttled` at end | `0x50000` | `0x0` | ✅ |

Stream rates at 30 fps, new PSU: depth 30.0 Hz · color 29.4 Hz · point cloud 29.9 Hz · gyro 202 Hz.
After `rover-scan` and `rover-scan-3d` came up: `/scan` 29.9 Hz, `/scan_3d` 29.9 Hz, color 24.1 Hz
(📋 re-check color under the full load).

**Companion, same day:** mean 5.091 V · min 4.832 V · 0 samples < 4.80 V · `0x0` over the first
164 samples after boot, **idle**. ⚠️ This is **not** the loaded verify that failed on 2026-11-11
(mean 4.915 V, 223 dips). The "no armed autonomy" hold stays until a loaded run passes.

⚠️ Not yet re-tested: on the old PSU, a `systemctl restart rover-camera` at 30 fps once left images
dead (IMU only) while a reboot recovered. It has not been shown to be a power fault. Today's 30 fps
start was a stop + cold start and came up clean.

---

## 7. Bring-up procedure

Order matters. Stopped or crashed camera ⇒ restart the camera **then** the scan converters,
or they sit at 0 Hz indefinitely.

1. **Companion first.** Confirm the FC link is live: `/fmu/out/vehicle_status_v1` and
   `/fmu/out/esc_status` at a non-zero rate, measured with a direct rclpy subscriber (the `ros2`
   CLI is not a reliable ruler). Confirm `rover-odometry` publishes `/odom`.
2. **ROZ-NAV2 perception** (enabled at boot; verify, don't assume): `rover-camera` →
   `rover-scan` → `rover-scan-3d` all `active`, **and** rates measured, e.g. `~/hz_probe.py`.
3. **Nav2 on ROZ-NAV2:** `sudo systemctl start rover-nav2`. Confirm the controller no longer
   logs `Timed out waiting for transform from base_link to odom`.
4. **AutoNav registration on the companion**, disarmed: restart `rover-autonav-mode` and confirm
   the arming-check handshake (not `is-active`). 🔴 PX4 will not register an external mode while
   armed, and an FC reboot wipes the registration without the node noticing.
5. Arming and run procedure: `setup_manual.md` §D6. 🔴 Armed autonomy is still **held** on the
   companion 5 V rail (§6).

Stopping a run: stop `rover-nav2` on ROZ-NAV2. Restarting it also clears the costmaps.

---

## 8. Verification checklist

| Check | Pass criterion | 2026-11-28 |
|---|---|---|
| Hostname / IP survive a reboot | `ROZ-NAV2`, `10.10.10.11` | ✅ |
| Time synced to companion | timesyncd synchronised to 10.10.10.10 | ✅ |
| Linger | `Linger=yes` | ✅ |
| 5 V rail, camera at 30 fps | 0 samples < 4.9 V, `0x0` | ✅ |
| Camera + scans at rate | depth/points/scan ≈ 30 Hz | ✅ |
| Cross-host DDS | companion receives ROZ-NAV2 topics | ✅ (camera gyro) |
| Companion `/odom` + `/tf` at ROZ-NAV2 | non-zero rate, no extrapolation errors | ❌ **blocked: no FC DDS (§9 item 1)** |
| TF latency across the link | 📋 to be measured with FC up | — |
| Nav2 active, TF available | no `Timed out waiting for transform` | ❌ blocked by the item above |
| No duplicate FC-side nodes on ROZ-NAV2 | `rover-odometry`, `rover-autonav-mode` inactive and masked | ❌ §9 item 2 |

---

## 9. Open items

1. 🔴 **FC → companion uXRCE-DDS link is down, and has been since about 2026-11-15** — *not* caused
   by the PSU swap. Evidence:
   - The agent journal's last `session established` is stamped 11-13. Boots before the RTC fit
     on 11-15 have a wrong clock, so treat that date as approximate. Every agent start since then
     (12) has had no session.
   - MAVLink on TELEM2 is healthy.
   - The FC config is correct: `UXRCE_DDS_CFG`=103 (TELEM3), `SER_TEL3_BAUD`=921600, matching
     the agent's `ttyAMA4` at 921600. It was read only, nothing written.
   - With the agent stopped, **0 bytes** arrived on `ttyAMA4` in 5–6 s. An FC reboot and a
     cable reseat at the FC changed nothing.
   - 🔑 **The discriminator:** the companion's UART4 **TX, GPIO12 (header pin 32), reads LOW
     constantly**. Every other UART TX idles HIGH (GPIO4/5, 14/15). Something is pulling the TX
     line to ground. Header pins 30 and 34 are GND, adjacent to 32/33.
   - The only `config.txt` change on 11-15 was `dtparam=rtc_bbat_vchg` (RTC battery). Fitting
     the battery meant handling the Pi, so a disturbed UART4 connector is the prime suspect.
   - ⏭ **Next test:** unplug the UART4 cable at the Pi header and re-read GPIO12. HIGH means the
     cable or seating is at fault; still LOW means the GPIO12 pad is damaged, so move DDS to
     another UART (config change, operator approval).
   - Until fixed, there is no `/odom`, no TF and no AutoNav registration.
2. 🔴 **`rover-nav2` pulls FC-side nodes onto ROZ-NAV2.** The unit (identical on both hosts) has
   `Wants=rover-camera rover-scan rover-odometry rover-autonav-mode`, so starting Nav2 on ROZ-NAV2
   **started its disabled `rover-odometry` and `rover-autonav-mode`** (observed 2026-11-28 11:03).
   Today the extra odometry publishes nothing because there is no FC data. With DDS restored it
   would publish a second `/odom` and `odom→base_link`. ⏭ **Fix, awaiting operator approval:** on
   ROZ-NAV2 only, `systemctl stop` + `mask rover-odometry rover-autonav-mode`. `Wants=` tolerates
   a masked unit, and `unmask` reverts. A drop-in cannot clear an inherited `Wants=`.
3. ⚠️ **`wifibroadcast@drone` is still `enabled` on ROZ-NAV2** (inactive today, no radio NIC
   fitted). The commissioning notes recorded it disabled. ⏭ `systemctl disable wifibroadcast@drone`
   on ROZ-NAV2, awaiting approval.
4. ⚠️ `autonav_goal.md` still describes the second Pi as telemetry + WFB only. A pointer to this
   document has been added there. The operator's text itself is unchanged.
5. ⚠️ Companion `Linger=no` (see §5.1).
6. 📋 Measure TF/`/odom` rate and latency at ROZ-NAV2 with the FC up, then decide whether Nav2's
   `transform_tolerance` needs to change for the extra network hop.
7. 📋 Loaded 5 V verify on the companion with the new PSU. Lifting the armed-autonomy hold depends
   on it.

---

## 10. Change log

| Date | Change |
|---|---|
| 2026-11-28 | Node commissioned: clone de-duplicated, network/time, linger, USB current, workspace synced. Camera stack moved from the companion. |
| 2026-11-28 | PSUs swapped on both Pis. ROZ-NAV2 rail verified at 15 and 30 fps (§6). Camera restored to `depth_fps:=30`. `rover-camera`, `rover-scan`, `rover-scan-3d` enabled at boot. `rover-nav2` started (flat config). FC DDS fault and the `Wants=` coupling found (§9). |
