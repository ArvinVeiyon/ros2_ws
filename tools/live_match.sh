#!/usr/bin/env bash
# READ-ONLY live map matching while the operator drives in Manual (on ROZ-NAV2). The deployed settings (visicp),
# a COPY of the map, publish_tf=false: nothing enters the live TF tree, nothing can move the rover.
#   tools/live_match.sh <map name> <seconds> [--legacy-crop]      Ctrl-C ends it early, with the summary
set -u; map=~/rover_data/maps/$1.db; dur=$2; ws=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd); C=$ws/src/rover_nav2/config
[ -f "$map" ] || { echo "no map $map"; exit 2; }
pgrep -x rtabmap >/dev/null && { echo "REFUSED: rtabmap already running"; exit 3; }
set +u; source /opt/ros/jazzy/setup.bash; source "$ws/install/setup.bash"; set -u
extra=(); [ "${3:-}" = --legacy-crop ] && extra=(--params-file "$C/rtabmap_legacy_crop.yaml")
W=~/rover_data/live_reloc/$(date +%Y%m%d_%H%M%S)_$1; mkdir -p "$W"; cp "$map" "$W/map.db"
setsid /opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args -r __node:=rtabmap --params-file "$C/rtabmap_localization.yaml" \
  --params-file "$C/rtabmap_lidar.yaml" --params-file "$C/rtabmap_visicp.yaml" "${extra[@]}" \
  -p publish_tf:=false -p use_sim_time:=false -p database_path:="$W/map.db" \
  -r rgb/image:=/camera/color/image_raw -r depth/image:=/camera/depth/image_raw -r rgb/camera_info:=/camera/color/camera_info \
  -r scan:=/scan_lidar >"$W/rtabmap.log" 2>&1 & p=$!
end() { trap - EXIT INT TERM; kill -INT -- "-$p" 2>/dev/null
        for _ in $(seq 40); do kill -0 "$p" 2>/dev/null || break; sleep 0.5; done
        kill -9 -- "-$p" 2>/dev/null; rm -f "$W/map.db"; echo "saved in $W"; }
trap end EXIT; trap : INT TERM
python3 "$ws/tools/live_match.py" "$dur" "$W/live.csv" | tee "$W/summary.txt"
