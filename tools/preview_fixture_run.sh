#!/usr/bin/env bash
# Run the preview planner fixture ISOLATED: domain 42, localhost-only discovery,
# planner started from the source tree, stopped afterwards. ~1 min.
#   tools/preview_fixture_run.sh            config as shipped (smoother OFF since v2)
#   tools/preview_fixture_run.sh --smooth   same tests, Smac smoother ON (comparison)
#   PREVIEW_PARAMS=<yaml>  run against a variant parameter file
# Safety class: read-only / host. Nothing here can publish /cmd_vel.
set -u
ws="$(cd "$(dirname "$0")/.." && pwd)"
params="${PREVIEW_PARAMS:-$ws/src/rover_nav2/config/nav2_preview.yaml}"   # PREVIEW_PARAMS: a variant YAML
log="$(mktemp -t preview_fixture.XXXXXX.log)"

export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash
[ -f "$ws/install/setup.bash" ] && source "$ws/install/setup.bash"; set -u

if [ "${1:-}" = "--smooth" ]; then
    tmp="$(mktemp -t nav2_preview_smooth.XXXXXX.yaml)"
    sed 's/smooth_path: false/smooth_path: true/' "$params" > "$tmp"
    [ "$(grep -c 'smooth_path: true' "$tmp")" = 2 ] || { echo "REFUSED: could not switch both smoothers on"; exit 3; }
    params="$tmp"
    echo "variant: Smac smoother ON ($params)"
fi

# Refuse if a planner or map->odom publisher is already running. Process evidence
# first: the ros2 daemon keeps listing dead nodes for minutes (a known trap here),
# so `ros2 node list` alone refused a clean domain on 2026-12-21. --no-daemon
# queries the live graph directly as the second ruler.
if pgrep -f "[_]_ns:=/preview" >/dev/null || pgrep -f "[p]review_fixture_map_odom" >/dev/null; then
    echo "REFUSED: preview processes already running:"; pgrep -af "[_]_ns:=/preview|[p]review_fixture_map_odom"; exit 3
fi
if timeout 10 ros2 node list --no-daemon 2>/dev/null | grep -qE 'planner_server|map_odom|static_transform'; then
    echo "REFUSED: domain 42 graph is not empty (planner or TF publisher on another process)"; exit 3
fi

echo "planner log: $log"
# Own process group: a backgrounded launch in a non-interactive shell IGNORES
# SIGINT, so killing only $lp left planner_server + the map->odom TF running
# (found 2026-12-21). Stop the whole group, then prove nothing is left.
setsid ros2 launch "$ws/src/rover_nav2/launch/nav2_preview.launch.py" \
    params_file:="$params" fixture_map_tf:=true > "$log" 2>&1 &
lp=$!
cleanup() {
    kill -TERM -- -"$lp" 2>/dev/null; sleep 3; kill -KILL -- -"$lp" 2>/dev/null
    if pgrep -f "[_]_ns:=/preview" >/dev/null || pgrep -f "[p]review_fixture_map_odom" >/dev/null; then
        echo "WARNING: preview processes still running:"; pgrep -af "[_]_ns:=/preview|[p]review_fixture_map_odom"
    fi
}
trap cleanup EXIT
sleep 4
# PREVIEW_FIXTURE_SCRIPT: run a diagnostic script instead, same isolation + cleanup.
PYTHONPATH="$ws/src/rover_preview:$ws/tools:${PYTHONPATH:-}" \
    timeout 150 python3 "${PREVIEW_FIXTURE_SCRIPT:-$ws/tools/preview_fixture_check.py}"
rc=$?
grep -E '\[(ERROR|FATAL)\]' "$log" | head -5
exit $rc
