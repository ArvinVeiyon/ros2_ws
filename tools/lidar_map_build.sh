#!/usr/bin/env bash
# Build an RTAB-Map database OFFLINE from a mapping bag (`field_record.sh start <label> --images`):
# rtabmap_mapping.yaml + rtabmap_lidar.yaml (visual retrieval, D500 ICP verification), sim time.
#   tools/lidar_map_build.sh <bag_dir> <out.db> [rate]     # rate default 0.3 (setup_manual E2)
# Safety class: read-only / host. Domain 42, localhost only. Writes only <out.db> (refuses to
# overwrite). JPEG colour (images-mode bags) goes through jpeg_to_raw.py; raw colour bags play
# directly. Long: about the bag's duration, plus starvation on SD cards (§17: 6.6 GB ran ~2x).
set -u
bag="${1:?bag dir}"; out="${2:?out.db}"; rate="${3:-0.3}"
[ -e "$out" ] && { echo "REFUSED: $out exists"; exit 3; }
ws="$(cd "$(dirname "$0")/.." && pwd)"
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source "$ws/install/setup.bash"; set -u
pgrep -x rtabmap >/dev/null && { echo "REFUSED: an rtabmap is already running"; exit 3; }
info="$(ros2 bag info "$bag" 2>/dev/null)"
grep -q "/scan_lidar " <<<"$info" || { echo "REFUSED: no /scan_lidar in $bag"; exit 3; }
log="${out%.db}.log"; pids=()
# rtabmap must DRAIN and save (setup_manual E2: a kill before "Saving database ... done!" loses
# the whole graph). INT the process groups, wait up to 150 s for rtabmap, only then -9.
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
            for _ in $(seq 150); do pgrep -x rtabmap >/dev/null || break; sleep 1; done
            for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
color=/camera/color/image_raw
if grep -q "/camera/color/image_raw/compressed " <<<"$info"; then
  setsid python3 "$ws/tools/jpeg_to_raw.py" >>"$log" 2>&1 & pids+=($!)
  color=/camera/color/image_raw/compressed
fi
setsid /opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args \
  --params-file "$ws/src/rover_nav2/config/rtabmap_mapping.yaml" \
  --params-file "$ws/src/rover_nav2/config/rtabmap_lidar.yaml" \
  -p database_path:="$(realpath -m "$out")" -p delete_db_on_start:=true \
  -r rgb/image:=/camera/color/image_raw -r depth/image:=/camera/depth/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info -r scan:=/scan_lidar \
  >>"$log" 2>&1 & pids+=($!)
sleep 15
echo "playing $bag (log: $log) ..."
ros2 bag play "$bag" --clock --rate "$rate" --read-ahead-queue-size 2000 \
  --topics "$color" /camera/color/camera_info /camera/depth/image_raw /scan_lidar /tf /tf_static \
  >>"$log" 2>&1
sleep 10
cleanup; trap - EXIT; pids=()
grep -q "Saving database.*done" "$log" || echo "⚠️  no 'Saving database ... done!' in $log -- the map may be EMPTY"
python3 - "$out" <<'PY'
import sqlite3, sys
c = sqlite3.connect(f'file:{sys.argv[1]}?mode=ro', uri=True)
nodes, kf = c.execute("select count(*), sum(weight>=0) from Node").fetchone()
scans = c.execute("select count(*) from Data where scan is not null and length(scan)>0").fetchone()[0]
links = dict(c.execute("select type, count(*) from Link group by type").fetchall())
print(f'{sys.argv[1]}: nodes {nodes} (keyframes {kf}), with scan {scans}, links by type {links} '
      '(0 neighbour, 1 global loop closure, 2 local space, 3 local time, ...)')
PY
