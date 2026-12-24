#!/usr/bin/env bash
# OFFLINE integration test of rover_nav_manager (domain 42, localhost). Nothing reaches the rover.
# Run: src/rover_nav_manager/test/offline/integ_test.sh  (needs ~/map_export/house_map_v4 from `rover-map map-get house_map_v4`,
# and codex-work/scripts/rover_map/nav_spool.py). fake_px4.py refuses to run outside domain 42 + LOCALHOST.
set -u
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; set -u
D=$(dirname "$0"); W=${TMPDIR:-/tmp}/nav_manager_integ; rm -rf $W; mkdir -p $W; export NAV_SPOOL=$W/spool; pids=()
C="python3 $HOME/codex-work/scripts/rover_map/nav_spool.py"
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
px4() { echo "$*" > $W/px4; }
st() { $C status | python3 -c "import json,sys; s=json.load(sys.stdin); print('   status:', s.get('state'), s.get('reason'), 'resumable', s.get('resumable'), 'step', (s.get('job') or {}).get('step'), 'pos_src', s.get('pos_source'), 'px4', s.get('px4'), 'dist', (s.get('job') or {}).get('distance_remaining'))"; }
poll() { for i in $(seq $1); do $C status >/dev/null; sleep 1; done; }
px4 4 1
setsid ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom >$W/tf1.log 2>&1 & pids+=($!)
setsid ros2 run tf2_ros static_transform_publisher --x -0.34 --y -0.56 --frame-id odom --child-frame-id base_link >$W/tf2.log 2>&1 & pids+=($!)
setsid python3 $D/fake_px4.py $W/px4 >$W/px4.log 2>&1 & pids+=($!)
setsid ros2 launch rover_nav2 nav2_map_nav.launch.py map:=$HOME/map_export/house_map_v4/house_map_v4.yaml >$W/nav2.log 2>&1 & pids+=($!)
setsid ros2 run rover_nav_manager nav_manager --ros-args -p spool:=$NAV_SPOOL -p map_name:=house_map_v4 -p allow_static_tf:=true >$W/mgr.log 2>&1 & pids+=($!)
setsid bash -c "ros2 topic echo /speed_limit nav2_msgs/msg/SpeedLimit" >$W/speed.log 2>&1 & pids+=($!)
setsid bash -c "ros2 topic echo --csv /nav_manager/motion_permit std_msgs/msg/Header" >$W/permit.log 2>&1 & pids+=($!)
permits() { local a=$(wc -l < $W/permit.log); sleep 2; echo "   motion permits in 2 s: $(( $(wc -l < $W/permit.log) - a ))"; }
for i in $(seq 90); do grep -q "Managed nodes are active" $W/nav2.log && break; sleep 1; done; sleep 4
echo "1 plan-preview to a free cell:"; $C cmd '{"cmd":"plan","goal":{"x":0.71,"y":1.29}}' 20 | cut -c1-160
echo "2 plan-preview into unknown space (outside the room):"; $C cmd '{"cmd":"plan","goal":{"x":5.0,"y":5.0}}' 20
L='{"cmd":"load","kind":"goto","goal":{"x":0.71,"y":1.29}}'
echo "3 load while DISARMED in Manual (store only):"; $C cmd "$L" | cut -c1-90; st; permits
echo "4 arm in Manual, then enter AutoNav -- must NOT start:"; px4 4 2; poll 1; px4 23 2; poll 2; st; permits
echo "5 nav-start while PX4 in Manual is refused:"; px4 4 2; sleep 1; $C cmd '{"cmd":"start"}' | cut -c1-90
echo "6 nav-start in AutoNav + armed:"; px4 23 2; sleep 1; $C cmd '{"cmd":"start"}' | cut -c1-70; poll 2; st; permits
echo "   /speed_limit msgs: $(grep -c 'speed_limit: 0.3' $W/speed.log)"
echo "7 PX4 leaves AutoNav (Hold):"; px4 4 2; sleep 1; st
px4 23 2; poll 2; echo "   back in AutoNav (must NOT resume by itself; plan KEPT, waiting_start resumable):"; st; permits
echo "7b nav-start = continue the kept plan:"; $C cmd '{"cmd":"start"}' | cut -c1-90; poll 2; st; permits
echo "7c disarm while driving, re-arm in AutoNav: still kept, no motion:"; px4 23 1; sleep 1; st; px4 23 2; poll 2; st; permits
echo "7d nav-start, then nav-stop (operator stop, plan kept):"; $C cmd '{"cmd":"start"}' | cut -c1-60; poll 2; permits
$C cmd '{"cmd":"stop"}' | cut -c1-70; poll 2; st; permits
$C cmd '{"cmd":"cancel"}' | cut -c1-60; echo "   after nav-cancel (dropped):"; st
echo "8 load + start, then G-Control stops polling (link lost):"; $C cmd "$L" >/dev/null; $C cmd '{"cmd":"start"}' | cut -c1-60; poll 2; sleep 6.5
python3 -c "import json; s=json.load(open('$NAV_SPOOL/status.json')); print('   status:', s['state'], s['reason'])"; permits
echo "9 mission load + start, then nav-cancel:"; $C cmd '{"cmd":"load","kind":"mission","name":"t","steps":[{"x":0.71,"y":1.29,"wait_s":5},{"x":-0.34,"y":-0.56}]}' | cut -c1-60; $C cmd '{"cmd":"start"}' | cut -c1-60; poll 2; st
$C cmd '{"cmd":"cancel"}' | cut -c1-80; st; permits
echo "10 malformed plan-preview start must not kill the manager:"; $C cmd '{"cmd":"plan","goal":{"x":0.71,"y":1.29},"start":{"x":1}}' | cut -c1-100; st
fix() { [ -n "$1" ] && echo "$1" > $W/px4.fix || rm -f $W/px4.fix; }
loc() { $C status | python3 -c "import json,sys; s=json.load(sys.stdin); print('   localised', s['localised'], 'last_fix_age_s', s['last_fix_age_s'], 'pos_src', s['pos_source'])"; }
echo "11 RTAB-Map runs but has NO match since it (re)started -- Start must be refused not_localised:"; fix restart; sleep 1.5; fix none; poll 1; loc
$C cmd "$L" >/dev/null; $C cmd '{"cmd":"start"}' | cut -c1-90; st; permits
echo "12 match accepted -> Start drives:"; fix ""; sleep 1.5; loc; $C cmd '{"cmd":"start"}' | cut -c1-60; poll 2; st; permits
echo "13 matches stop while driving -> still driving at 3 s, stopped by 6.5 s:"; fix none; poll 3; st; poll 3; sleep 0.5; loc; st; permits
echo "14 match back -> holds, no motion until Start:"; fix ""; poll 2; loc; st; permits; $C cmd '{"cmd":"start"}' | cut -c1-90; poll 1; st
echo "15 RTAB-Map restarts while driving (ref_id goes back) -> stops at once:"; fix restart; sleep 1.5; loc; st; permits
echo "16 no /info at all -> Start refused not_localised:"; fix off; poll 6; loc; $C cmd "$L" >/dev/null; $C cmd '{"cmd":"start"}' | cut -c1-90; $C cmd '{"cmd":"cancel"}' | cut -c1-60; fix ""
echo "--- nav2 goal events:"; grep -E "Received goal|Goal canceled|cancel|Begin navigating|succeeded|aborted|Goal was canceled" $W/nav2.log | sed 's/\x1b\[[0-9;]*m//g' | cut -c1-140 | tail -14
echo "--- manager errors:"; grep -iE "error|traceback" $W/mgr.log | head -5
