#!/usr/bin/env bash
# Switch the live AutoNav service to config/map_nav.yaml (motion permit required, 0.30 m/s, position wait).
#   sudo ~/ros2_ws/tools/deploy/autonav_map_nav.sh on      restart with the permit REQUIRED: AutoNav then moves
#                                                          only for rover_nav_manager, not for the old rover-nav2 runs
#   sudo ~/ros2_ws/tools/deploy/autonav_map_nav.sh off     back to the service as it was (new program, permit off)
# ⛔ Rover DISARMED: PX4 refuses to register a mode while armed, and this restarts the node.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run it with sudo"; exit 1; }
d=/etc/systemd/system/rover-autonav-mode.service.d; f=$d/map_nav.conf
case "${1:-}" in
  on) mkdir -p "$d"; cat >"$f" <<'C'
# written by ros2_ws/tools/deploy/autonav_map_nav.sh
[Service]
ExecStart=
ExecStart=/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/roz/ros2_ws/install/setup.bash && exec ros2 run autonav_mode autonav_mode --ros-args --params-file /home/roz/ros2_ws/install/autonav_mode/share/autonav_mode/config/map_nav.yaml'
C
      ;;
  off) rm -f "$f" ;;
  *) echo "usage: $0 on|off"; exit 2 ;;
esac
systemctl daemon-reload
systemctl restart rover-autonav-mode
sleep 12
journalctl -u rover-autonav-mode --since "-15 s" --no-pager | grep -E "motion permit|position wait|Reply|terminate" || true
systemctl is-active rover-autonav-mode
