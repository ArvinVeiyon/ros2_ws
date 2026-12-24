#!/usr/bin/env bash
# OFFLINE test of the rover-map nav commands (ROVER_MAP_NAV_LOCAL=1) against an offline manager.
# ⚠️ Writes then DELETES house_map_v4 places/missions on ROZ-NAV2 (read-only otherwise).
set -u
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; set -u
D=$(dirname "$0"); W=${TMPDIR:-/tmp}/nav_manager_cli; rm -rf $W; mkdir -p $W; export NAV_SPOOL=$W/spool ROVER_MAP_NAV_LOCAL=1; pids=()
R=/home/roz/bin/rover-map
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done
            ssh roz@10.10.10.11 'rm -f ~/rover_data/maps/house_map_v4.places.json ~/rover_data/maps/house_map_v4.missions.json'; }
trap cleanup EXIT
echo "4 1" > $W/px4
setsid ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom >$W/tf1.log 2>&1 & pids+=($!)
setsid ros2 run tf2_ros static_transform_publisher --x -0.34 --y -0.56 --frame-id odom --child-frame-id base_link >$W/tf2.log 2>&1 & pids+=($!)
setsid python3 $D/fake_px4.py $W/px4 >$W/px4.log 2>&1 & pids+=($!)
setsid ros2 launch rover_nav2 nav2_map_nav.launch.py map:=$HOME/map_export/house_map_v4/house_map_v4.yaml >$W/nav2.log 2>&1 & pids+=($!)
setsid ros2 run rover_nav_manager nav_manager --ros-args -p spool:=$NAV_SPOOL -p map_name:=house_map_v4 -p allow_static_tf:=true >$W/mgr.log 2>&1 & pids+=($!)
for i in $(seq 90); do grep -q "Managed nodes are active" $W/nav2.log && break; sleep 1; done; sleep 4
t() { echo "== $1"; shift; "$@" 2>&1 | cut -c1-170; echo "   rc=${PIPESTATUS[0]}"; }
t "nav-status" $R nav-status
t "plan-preview on the WRONG map" bash -c "echo '{\"goal\":{\"x\":0.71,\"y\":1.29}}' | $R plan-preview house_map_v5"
t "plan-preview goal" bash -c "echo '{\"goal\":{\"x\":0.71,\"y\":1.29}}' | $R plan-preview house_map_v4"
t "plan-preview by place, no places on v4" bash -c "echo '{\"place\":\"p1\"}' | $R plan-preview house_map_v4"
SHA=$(python3 -c "import json;print(json.load(open('$HOME/map_export/house_map_v4/meta.json'))['result']['sha256'])")
echo "{\"map\":\"house_map_v4\",\"sha256\":\"$SHA\",\"places\":[{\"id\":\"p1\",\"name\":\"Far\",\"x\":0.71,\"y\":1.29,\"yaw\":null},{\"id\":\"p2\",\"name\":\"Start\",\"x\":-0.34,\"y\":-0.56,\"yaw\":0}]}" | $R places-put house_map_v4 >/dev/null
echo '{"map":"house_map_v4","missions":[{"id":"m1","name":"Loop","steps":[{"place":"p1","wait_s":3},{"place":"p2","wait_s":0}]}]}' | $R missions-put house_map_v4 >/dev/null
t "plan-preview by place (sha matches)" bash -c "echo '{\"place\":\"p1\"}' | $R plan-preview house_map_v4"
t "goto-load (disarmed, store only)" bash -c "echo '{\"place\":\"p1\"}' | $R goto-load house_map_v4"
t "nav-start while PX4 not in AutoNav" $R nav-start
t "nav-cancel (drops the loaded plan)" $R nav-cancel
echo "23 2" > $W/px4; sleep 1
t "mission-load m1" bash -c "echo '{\"mission\":\"m1\"}' | $R mission-load house_map_v4"
t "nav-status (armed in AutoNav, not started)" $R nav-status
J() { $R nav-status | python3 -c "import json,sys; s=json.load(sys.stdin); print(json.dumps({'plan_id': (s.get('plan') or {}).get('plan_id'), 'stop_seq': s['stop_seq']}))"; }
OLD=$(J); echo "   G-Control saw: $OLD"
t "nav-stop arrives FIRST (no job yet: no-op, but stop_seq moves)" $R nav-stop
t "the OLDER guarded nav-start arrives after it -> stale_start" bash -c "echo '$OLD' | $R nav-start"
NEW=$(J); WRONG=$(echo "$NEW" | python3 -c "import json,sys; d=json.load(sys.stdin); d['plan_id']='not-this-plan'; print(json.dumps(d))")
t "guarded nav-start, wrong plan_id -> plan_changed" bash -c "echo '$WRONG' | $R nav-start"
t "nav-watch: 2 heartbeats -> 2 status lines" bash -c "(echo hb; sleep 0.6; echo hb) | $R nav-watch | python3 -c \"import json,sys; [print(json.loads(l)['state'], json.loads(l)['stop_seq']) for l in sys.stdin]\""
t "guarded nav-start with current values -> drives" bash -c "echo '$NEW' | $R nav-start"
t "nav-status" $R nav-status
t "nav-stop (keeps the job)" $R nav-stop
t "nav-status after stop (waiting_start operator_stop resumable)" bash -c "$R nav-status | python3 -c \"import json,sys; s=json.load(sys.stdin); print(s['state'], s['reason'], 'resumable', s['resumable'], 'step', s['job']['step'], s['job']['resume'])\""
t "nav-stop again (idempotent)" $R nav-stop
t "nav-start (continue)" $R nav-start
t "goto-load while a mission runs" bash -c "echo '{\"place\":\"p2\"}' | $R goto-load house_map_v4"
t "nav-cancel" $R nav-cancel
t "unknown mission" bash -c "echo '{\"mission\":\"zz\"}' | $R mission-load house_map_v4"
