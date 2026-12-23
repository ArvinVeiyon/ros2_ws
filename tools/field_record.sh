#!/usr/bin/env bash
# Field recorder — the ROS side of a field test, next to the FC's own ULog.  (2026-12-19)
#
# The FC ULog (SDLOG_MODE 0 = arm → disarm) already holds ESC rpm/current (~170 Hz),
# sticks, GPS, battery and attitude. It does NOT hold what the companion side saw or
# decided: /scan and /scan_3d (the only stop-distance ruler besides tape — wheel rpm
# cannot measure a stop), /odom, the camera IMU, the TF in force, and AutoNav's own
# collision-diag lines (/rosout). This records those, plus the PX4 topics needed to
# line the two logs up. No images: a light bag a Pi can write all session.
#
# Runs on ROZ-NAV2 (10.10.10.11): camera, scan and Nav2 live there, 35 GB free.
#   tools/field_record.sh start [label]   # e.g. start pivots_outdoor
#   tools/field_record.sh start [label] --images
#                                          # + camera colour (JPEG) + depth (raw) + infos: a
#                                          #   MAPPING bag for offline RTAB-Map (~1 GB/min; raw
#                                          #   colour would be ~2 GB/min). Used for the 12-23
#                                          #   lidar map (indoor_mapping_slam §18).
#   tools/field_record.sh status          # running? size? per-topic live check
#   tools/field_record.sh stop
# Output: ~/rover_data/field/<YYYYmmdd_HHMMSS>_<label>/  (mcap) + meta.txt
#
# ⛔ Never commands the rover, never writes a parameter. A bag that is running is NOT
#    proof that topics are flowing — `status` measures them.

source /opt/ros/jazzy/setup.bash             # ROS setup scripts are not `set -u` clean
source "$HOME/ros2_ws/install/setup.bash"
set -u

ROOT="$HOME/rover_data/field"
PIDF="$ROOT/.recorder.pid"
DIRF="$ROOT/.recorder.dir"

TOPICS=(
  # companion / Nav2 side
  /scan /scan_3d /scan_lidar /odom /tf /tf_static /cmd_vel /cmd_vel_nav /rosout
  /camera/accel/sample /camera/gyro/sample /camera/device_status
  # PX4 side (for aligning with the ULog and for runs where no ULog is pulled)
  /fmu/out/vehicle_status_v1 /fmu/out/manual_control_setpoint /fmu/out/input_rc
  /fmu/out/esc_status /fmu/out/battery_status_v1 /fmu/out/vehicle_attitude
  /fmu/out/vehicle_gps_position /fmu/out/failsafe_flags
  /fmu/out/rover_throttle_setpoint /fmu/out/rover_steering_setpoint
  # what AutoNav commanded
  /fmu/in/rover_speed_setpoint /fmu/in/rover_rate_setpoint
  /fmu/in/rover_throttle_setpoint /fmu/in/rover_steering_setpoint
)

# Topics that MUST be flowing for the evidence to mean anything.
MUST=(/scan /odom /camera/accel/sample /fmu/out/esc_status /fmu/out/vehicle_status_v1 /fmu/out/manual_control_setpoint)
IMAGE_TOPICS=(/camera/color/image_raw/compressed /camera/color/camera_info
              /camera/depth/image_raw /camera/depth/camera_info)
# ...plus these when recording --images (start AND status: status read meta.txt, 12-24 fix —
# before it, status never measured them and rover-map reported them null)
IMAGE_MUST=(/camera/color/image_raw/compressed /camera/depth/image_raw /scan_lidar)

running() { [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; }

live_check() {
  # Direct rclpy subscribers, 4 s per topic; the ros2 CLI is an unreliable ruler on this rover.
  # Discovery keeps running for the whole check: each topic is subscribed when it appears and
  # measured over ITS OWN 4 s (ceiling 10 s). A fixed 3 s discovery window missed the camera and
  # lidar topics under load (12-23: discovery took 2.0 s at load 1.8) and called them DEAD.
  # QoS follows the publisher: best-effort on the camera's 600 KB depth frames drops fragments.
  # UNKNOWN = found late, ceiling hit before any message -- not measured fairly, so not DEAD.
  python3 - "${MUST[@]}" <<'PY'
import sys, time, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
WINDOW, CEILING = 4.0, 10.0
rclpy.init(); n = rclpy.create_node('field_record_check')
want = sys.argv[1:]; seen = {t: 0 for t in want}; since = {}
t0 = last_scan = time.time()
def subscribe_new():
    for t, types in n.get_topic_names_and_types():
        pubs = n.get_publishers_info_by_topic(t) if t in seen and t not in since else []
        if not pubs:
            continue
        rel = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
        q = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE,
                       reliability=ReliabilityPolicy.RELIABLE if rel else ReliabilityPolicy.BEST_EFFORT)
        n.create_subscription(get_message(types[0]), t,
                              lambda m, t=t: seen.__setitem__(t, seen[t] + 1), q)
        since[t] = time.time()
while True:
    rclpy.spin_once(n, timeout_sec=0.1)
    now = time.time()
    if now - last_scan >= 0.5 or now == t0:
        subscribe_new(); last_scan = now
    if now - t0 >= CEILING:
        break
    if len(since) == len(want) and now - max(since.values()) >= WINDOW:
        break
bad = 0
now = time.time()
for t in want:
    if t not in since:                  # no publisher in 10 s = a dead node, not slow discovery
        bad += 1
        print(f"  DEAD {t:42s}    0.0 Hz  (no publisher in {CEILING:.0f} s)"); continue
    span = now - since[t]
    hz = seen[t] / span
    if span < WINDOW and seen[t] == 0:
        print(f"  UNKNOWN {t:42s}    -   Hz  (only {span:.1f} s measured)"); continue
    ok = hz > 0.5
    bad += not ok
    print(f"  {'OK  ' if ok else 'DEAD'} {t:42s} {hz:6.1f} Hz")
sys.exit(1 if bad else 0)
PY
}

case "${1:-}" in
  start)
    if running; then echo "already recording -> $(cat "$DIRF")"; exit 1; fi
    label="${2:-run}"
    if [ "${3:-}" = "--images" ]; then
      TOPICS+=("${IMAGE_TOPICS[@]}")
      MUST+=("${IMAGE_MUST[@]}")
      echo "images ON: ~1 GB/min, $(df -h --output=avail "$HOME" | tail -1 | tr -d ' ') free"
    fi
    out="$ROOT/$(date +%Y%m%d_%H%M%S)_${label}"
    mkdir -p "$ROOT"
    echo "live check (4 s):"
    live_check || echo "⚠️  a MUST topic is dead — recording anyway, but fix it before trusting this run"
    ros2 bag record -s mcap -o "$out" "${TOPICS[@]}" >"$ROOT/.recorder.log" 2>&1 &
    echo $! >"$PIDF"; echo "$out" >"$DIRF"
    sleep 3
    {
      echo "started $(date -Is)  label=$label  host=$(hostname)  images=${3:-no}"
      echo "ros2_ws $(git -C "$HOME/ros2_ws" log -1 --format='%h %s')"
      echo "camera TF: $(pgrep -af '[s]tatic_transform_publisher' | grep -o -- '--x.*camera_link')"
      echo "uptime: $(cut -d' ' -f1 /proc/uptime) s"
    } >"$out/meta.txt" 2>/dev/null || true
    if running; then echo "recording -> $out"; else echo "❌ recorder died:"; tail -5 "$ROOT/.recorder.log"; exit 1; fi
    ;;
  status)
    if running; then
      d="$(cat "$DIRF")"; echo "recording -> $d  ($(du -sh "$d" | cut -f1))"
      grep -q 'images=--images' "$d/meta.txt" 2>/dev/null && MUST+=("${IMAGE_MUST[@]}")
      live_check
    else
      echo "not recording"
    fi
    ;;
  stop)
    if ! running; then echo "not recording"; exit 0; fi
    kill -INT "$(cat "$PIDF")"
    for _ in $(seq 20); do running || break; sleep 0.5; done
    # Still alive after 10 s => keep the pid file, or the next status/stop would call it stopped.
    if running; then echo "❌ recorder still running after 10 s (pid $(cat "$PIDF")) — not saved yet"; exit 1; fi
    d="$(cat "$DIRF")"; rm -f "$PIDF"
    echo "stopped $(date -Is)" >>"$d/meta.txt"
    echo "saved -> $d  ($(du -sh "$d" | cut -f1))"
    ros2 bag info "$d" 2>/dev/null | grep -E "Duration|Messages:" | head -2
    ;;
  *)
    sed -n '2,20p' "$0"; exit 2 ;;
esac
