#!/usr/bin/env bash
# Relocalization ruler: replay a bag in LOCALIZATION mode against a COPY of a map and count what
# RTAB-Map ACCEPTED (from /info, tools/rtabmap_info_count.py), plus the rejections in its log.
#   tools/reloc_check.sh <map.db> <bag_dir> [--visual] [--save]
# Default = the live setup (rtabmap_localization + _lidar + _visicp); --visual = camera only.
# ⚠️ Maps built before 2026-12-24 (image crop): use map_eval.sh --legacy-crop instead.
# --save writes the raw result to <map>.reloc.json beside the map (rover-map list serves it).
# ⚠️ Use a bag that did NOT build the map (§17-18: the map's own bag is not an honest test).
# Safety class: read-only / host. Domain 42, localhost only; the real map is never written.
set -u
map="${1:?map.db}"; bag="${2:?bag dir}"; mode=""; save=0
for a in "${@:3}"; do
  case "$a" in --visual) mode=--visual ;; --save) save=1 ;; *) echo "unknown option $a"; exit 2 ;; esac
done
ws="$(cd "$(dirname "$0")/.." && pwd)"
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source "$ws/install/setup.bash"; set -u
pgrep -x rtabmap >/dev/null && { echo "REFUSED: an rtabmap is already running"; exit 3; }
work="$(mktemp -d -t reloc_check.XXXXXX)"; cp -p "$map" "$work/map.db"
info="$(ros2 bag info "$bag" 2>/dev/null)"; pids=()
# rtabmap must DRAIN and save (setup_manual E2: a kill before "Saving database ... done!" loses
# the whole graph). INT the process groups, wait up to 150 s for rtabmap, only then -9.
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
            for _ in $(seq 150); do pgrep -x rtabmap >/dev/null || break; sleep 1; done
            for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
params=(--params-file "$ws/src/rover_nav2/config/rtabmap_localization.yaml")
topics=(/camera/color/camera_info /camera/depth/image_raw /tf /tf_static)
remaps=(-r rgb/image:=/camera/color/image_raw -r depth/image:=/camera/depth/image_raw
        -r rgb/camera_info:=/camera/color/camera_info)
if [ "$mode" != "--visual" ]; then
  grep -q "/scan_lidar " <<<"$info" || { echo "REFUSED: no /scan_lidar in $bag (use --visual)"; exit 3; }
  params+=(--params-file "$ws/src/rover_nav2/config/rtabmap_lidar.yaml"
           --params-file "$ws/src/rover_nav2/config/rtabmap_visicp.yaml")
  topics+=(/scan_lidar); remaps+=(-r scan:=/scan_lidar)
fi
if grep -q "/camera/color/image_raw/compressed " <<<"$info"; then
  setsid python3 "$ws/tools/jpeg_to_raw.py" >"$work/jpeg.log" 2>&1 & pids+=($!)
  topics+=(/camera/color/image_raw/compressed)
else
  topics+=(/camera/color/image_raw)
fi
setsid python3 "$ws/tools/rtabmap_info_count.py" "$work/info.csv" >"$work/count.log" 2>&1 & pids+=($!)
setsid /opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args "${params[@]}" \
  -p use_sim_time:=true -p database_path:="$work/map.db" "${remaps[@]}" \
  >"$work/rtabmap.log" 2>&1 & pids+=($!)
sleep 25                                    # restore the DB first
echo "replaying $bag against a copy of $map (work dir $work) ..."
ros2 bag play "$bag" --clock --read-ahead-queue-size 2000 --topics "${topics[@]}" >"$work/play.log" 2>&1
sleep 10
cleanup; trap - EXIT
cat "$work/count.log" | grep -E "ACCEPTED|frames"
echo "rejected (log): $(grep -c 'Rejected loop closure' "$work/rtabmap.log")"
grep -oE "Not enough inliers [0-9]+/[0-9]+|ICP|icp[^ ]*" "$work/rtabmap.log" | sort | uniq -c | sort -rn | head -5
# Raw numbers only: PASS/FAIL is decided by the reader (rover-map), so the criterion can change
# without a re-run. median_err_m needs ground truth, which only the map's OWN bag has -- and that
# bag is not an honest test (§17-18) -> null.
[ "$save" = 1 ] && python3 - "$work/count.log" "$work/rtabmap.log" "$map" "$bag" "${mode:---lidar}" <<'EOF'
import json, os, re, sys, time
count, log, mp, bag, mode = sys.argv[1:]
m = re.search(r'frames (\d+) \| ACCEPTED loop closures (\d+)', open(count).read())
out = os.path.splitext(mp)[0] + '.reloc.json'
r = {'test_bag': os.path.basename(os.path.normpath(bag)),
     'total': int(m.group(1)) if m else None, 'accepted': int(m.group(2)) if m else None,
     'rejected': open(log, errors='replace').read().count('Rejected loop closure'),
     'median_err_m': None, 'mode': mode.lstrip('-'),
     'checked_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())}
json.dump(r, open(out, 'w'))
print('saved ->', out, json.dumps(r))
EOF
