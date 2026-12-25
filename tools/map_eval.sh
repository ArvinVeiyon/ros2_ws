#!/usr/bin/env bash
# Compare relocalization setups on a NEW map, from the evening mapping drive, in one go:
#   tools/map_eval.sh <map.db> <reloc_bag> [--self <mapping_bag>] [--variants vis,icp,visicp] [--legacy-crop] [--out DIR]
# <reloc_bag> = the SEPARATE 1-2 min drive from another start spot (the honest relocalization test).
# --self      = also replay the bag that BUILT the map: accuracy against the map's OPTIMISED poses
#               (rtabmap-export, never Node.pose -- indoor_mapping_slam §18). Long: ~bag length per variant.
# Variants (localization mode, each on its own COPY of the map):
#   vis    camera only        rtabmap_localization.yaml                              (Reg/Strategy 0)
#   icp    camera + D500 ICP  + rtabmap_lidar.yaml                                   (Reg/Strategy 1)
#   visicp visual then ICP    + rtabmap_lidar.yaml + rtabmap_visicp.yaml = THE LIVE SETUP (Reg/Strategy 2)
# --legacy-crop = map built before 2026-12-24, with the 35 % image crop (rtabmap_legacy_crop.yaml)
# Then tools/map_eval.py scores every run and prints one table (raw numbers; the pass rule is the
# operator's: RELOC_MIN_ACCEPT_RATIO in rover_map.py).
# Safety class: read-only / host. Domain 42, localhost only; the real map is never written.
# Run it where the bags are (ROZ-NAV2, ~/rover_data/field/<bag>), with the rover idle.
set -u
map="${1:?map.db}"; reloc="${2:?reloc bag dir}"; shift 2
self=""; variants="vis,icp,visicp"; out=""; crop=""
while [ $# -gt 0 ]; do
  case "$1" in
    --self) self="${2:?--self needs a bag}"; shift 2 ;;
    --variants) variants="${2:?}"; shift 2 ;;
    --legacy-crop) crop=1; shift ;;
    --out) out="${2:?}"; shift 2 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
done
ws="$(cd "$(dirname "$0")/.." && pwd)"
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source "$ws/install/setup.bash"; set -u
pgrep -x rtabmap >/dev/null && { echo "REFUSED: an rtabmap is already running"; exit 3; }
[ -f "$map" ] || { echo "REFUSED: no map $map"; exit 3; }
for b in "$reloc" $self; do [ -f "$b/metadata.yaml" ] || { echo "REFUSED: $b is not a bag"; exit 3; }; done
out="${out:-$HOME/rover_data/map_eval/$(basename "${map%.db}")_$(date +%Y%m%d_%H%M)}"
[ -e "$out" ] && { echo "REFUSED: $out exists"; exit 3; }
mkdir -p "$out"
echo "map $map | reloc $reloc | self ${self:-none} | variants $variants -> $out"

# Ground truth for --self: the map's optimised graph (full global optimisation), on a copy.
if [ -n "$self" ]; then
  mkdir -p "$out/gt"; cp -p "$map" "$out/gt/map.db"
  rtabmap-export --poses --poses_format 11 --output_dir "$out/gt" "$out/gt/map.db" >"$out/gt/export.log" 2>&1
  rm -f "$out/gt/map.db"
  ls "$out"/gt/*_poses.txt >/dev/null 2>&1 || { echo "REFUSED: rtabmap-export gave no poses ($out/gt/export.log)"; exit 3; }
fi
sha256sum "$map" "$ws"/src/rover_nav2/config/rtabmap_*.yaml >"$out/inputs.sha256"   # what was judged

pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
            for _ in $(seq 150); do pgrep -x rtabmap >/dev/null || break; sleep 1; done
            for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done; pids=(); }
trap cleanup EXIT
trap 'exit 130' INT TERM     # else bash goes on with the next step after an interrupted replay

run() {   # run <variant> <bag> <tag>
  local v="$1" bag="$2" w="$out/$3_$1" info params topics remaps
  mkdir -p "$w"; cp -p "$map" "$w/map.db"
  info="$(ros2 bag info "$bag" 2>/dev/null)"
  params=(--params-file "$ws/src/rover_nav2/config/rtabmap_localization.yaml")
  topics=(/camera/color/camera_info /camera/depth/image_raw /tf /tf_static)
  remaps=(-r rgb/image:=/camera/color/image_raw -r depth/image:=/camera/depth/image_raw
          -r rgb/camera_info:=/camera/color/camera_info)
  if [ "$v" != vis ]; then
    grep -q "/scan_lidar " <<<"$info" || { echo "  $3 $v: SKIPPED, no /scan_lidar in $bag"; return; }
    params+=(--params-file "$ws/src/rover_nav2/config/rtabmap_lidar.yaml")
    topics+=(/scan_lidar); remaps+=(-r scan:=/scan_lidar)
  fi
  [ "$v" = visicp ] && params+=(--params-file "$ws/src/rover_nav2/config/rtabmap_visicp.yaml")
  [ -n "$crop" ] && params+=(--params-file "$ws/src/rover_nav2/config/rtabmap_legacy_crop.yaml")
  if grep -q "/camera/color/image_raw/compressed " <<<"$info"; then
    setsid python3 "$ws/tools/jpeg_to_raw.py" >"$w/jpeg.log" 2>&1 & pids+=($!)
    topics+=(/camera/color/image_raw/compressed)
  else
    topics+=(/camera/color/image_raw)
  fi
  setsid python3 "$ws/tools/rtabmap_info_count.py" "$w/info.csv" >"$w/count.log" 2>&1 & pids+=($!)
  setsid /opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args "${params[@]}" \
    -p use_sim_time:=true -p database_path:="$w/map.db" "${remaps[@]}" >"$w/rtabmap.log" 2>&1 & pids+=($!)
  sleep 25                                  # restore the DB first
  echo "  $(date +%T) $3 $v: replaying $(basename "$bag") ..."
  ros2 bag play "$bag" --clock --read-ahead-queue-size 2000 --topics "${topics[@]}" >"$w/play.log" 2>&1 ||
    echo "bag play failed" >"$w/FAILED"
  kill -0 "${pids[-1]}" 2>/dev/null || echo "rtabmap died" >"$w/FAILED"
  sleep 10; cleanup
  rm -f "$w/map.db"                         # a copy; keeps the result folder small
  echo "  $(date +%T) $3 $v: $(grep -E 'frames' "$w/count.log")"
}

IFS=, read -ra vs <<<"$variants"
for v in "${vs[@]}"; do run "$v" "$reloc" reloc; done      # the honest test first
if [ -n "$self" ]; then for v in "${vs[@]}"; do run "$v" "$self" self; done; fi
trap - EXIT
python3 "$ws/tools/map_eval.py" "$out" | tee "$out/summary.txt"
missing=""                                  # a skipped or crashed run must not pass unnoticed
for b in reloc ${self:+self}; do for v in "${vs[@]}"; do
  [ "$(wc -l 2>/dev/null <"$out/${b}_$v/info.csv" || echo 0)" -gt 1 ] && [ ! -e "$out/${b}_$v/FAILED" ] || missing+=" ${b}_$v"
done; done
[ -z "$missing" ] || { echo "INCOMPLETE, no or partial result for:$missing" | tee -a "$out/summary.txt"; exit 1; }
