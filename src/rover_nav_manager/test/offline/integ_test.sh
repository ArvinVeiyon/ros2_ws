#!/usr/bin/env bash
# OFFLINE integration test of rover_nav_manager (domain 42, localhost). Nothing reaches the rover.
# Run: src/rover_nav_manager/test/offline/integ_test.sh  (needs ~/map_export/house_map_v4 from `rover-map map-get house_map_v4`,
# and codex-work/scripts/rover_map/nav_spool.py). fake_px4.py refuses to run outside domain 42 + LOCALHOST.
set -u
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; set -u
D=$(dirname "$0"); W=${TMPDIR:-/tmp}/nav_manager_integ; rm -rf $W; mkdir -p $W; export NAV_SPOOL=$W/spool; pids=()
SRC=$(cd "$D/../.." && pwd); export PYTHONPATH=$SRC:$PYTHONPATH      # the code beside this test, not the installed one
C="python3 ${NAV_SPOOL_PY:-$HOME/codex-work/scripts/rover_map/nav_spool.py}"
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
px4() { echo "$*" > $W/px4; }
F=0; bad() { echo "   ^^ FAIL: $*"; F=$((F + 1)); }
# has <regex> cmd...: the output must match.   is <state-regex>: nav-status.   permits <0|+>.
has() { local w=$1 o; shift; o=$("$@" 2>&1); echo "   ${o:0:160}"; grep -qE "$w" <<<"$o" || bad "expected $w"; }
is() { local o; o=$(st); echo "$o"; grep -qE "status: $1" <<<"$o" || bad "expected $1"; }
st() { $C status | python3 -c "import json,sys; s=json.load(sys.stdin); print('   status:', s.get('state'), s.get('reason'), 'resumable', s.get('resumable'), 'step', (s.get('job') or {}).get('step'), 'pos_src', s.get('pos_source'), 'px4', s.get('px4'), 'dist', (s.get('job') or {}).get('distance_remaining'))"; }
beat() { cut -d' ' -f1 /proc/uptime > $NAV_SPOOL/keepalive; }                      # what nav-watch does for a beat that proves the link
poll() { for i in $(seq $1); do beat; sleep 1; done; }
start() { beat; sleep 0.3; $C cmd "$($C status | python3 -c "import json,sys; s=json.load(sys.stdin); p=s.get('plan') or s.get('job') or {}
print(json.dumps({'cmd':'start','plan_id':p.get('plan_id') or 'none','stop_seq':s['stop_seq'],'epoch':s['position']['epoch'],'sha256':s['position']['reference_id']}))")"; }
px4 4 1
mapdir() { # a copy of house_map_v4 with an explicit "no zones" file
  mkdir -p $W/map; cp $HOME/map_export/house_map_v4/house_map_v4.{png,yaml} $W/map/
  sed -i 's/^free_thresh:.*/free_thresh: 0.10/' $W/map/house_map_v4.yaml      # this old export says 0.25: grey = never mapped would be free, and the manager refuses that
  echo "{\"map\":\"house_map_v4\",\"map_sha256\":\"$(sha256sum < $W/map/house_map_v4.png | cut -d' ' -f1)\",\"zones\":[]}" > $W/map/nogo.json
  python3 $HOME/ros2_ws/tools/nogo_mask.py $W/map
  python3 -c "import json,sys; sys.path.insert(0,'$SRC'); from rover_nav_manager import revision as r
json.dump({'accepted_revision': {'db_sha256': 'd'*64, **r.exported('$W/map','house_map_v4')}}, open('$W/map/reloc.json','w'))"; }
mapdir
setsid python3 $D/fake_px4.py $W/px4 >$W/px4.log 2>&1 & pids+=($!)
setsid env ROVER_NAV2_CONFIG=$SRC/../rover_nav2/config ros2 launch $SRC/../rover_nav2/launch/nav2_map_nav.launch.py map:=$W/map/house_map_v4.yaml >$W/nav2.log 2>&1 & pids+=($!)
setsid ros2 run rover_nav_manager nav_manager --ros-args -p indoor:=false -p spool:=$NAV_SPOOL -p map_name:=house_map_v4 -p nogo_file:=$W/map/nogo.json -p accepted_file:=$W/map/reloc.json -p map_db_sha256:=$(printf 'd%.0s' $(seq 64)) >$W/mgr.log 2>&1 & pids+=($!)
setsid bash -c "ros2 topic echo /speed_limit nav2_msgs/msg/SpeedLimit" >$W/speed.log 2>&1 & pids+=($!)
setsid bash -c "ros2 topic echo --csv /nav_manager/motion_permit std_msgs/msg/Header" >$W/permit.log 2>&1 & pids+=($!)
permits() { local a=$(wc -l < $W/permit.log); sleep 2; local n=$(( $(wc -l < $W/permit.log) - a )); echo "   motion permits in 2 s: $n"
  if [ "$1" = 0 ]; then [ $n = 0 ] || bad "expected none"; else [ $n -ge 10 ] || bad "expected a steady stream"; fi; }
for i in $(seq 90); do grep -q "Managed nodes are active" $W/nav2.log && break; sleep 1; done; sleep 4
fix() { [ -n "$1" ] && echo "$1" > $W/px4.fix || rm -f $W/px4.fix; }
want_loc() { local o; o=$(loc); echo "$o"; grep -q "localised $1" <<<"$o" || bad "expected localised $1"; }
loc() { $C status | python3 -c "import json,sys; s=json.load(sys.stdin); print('   localised', s['localised'], 'last_fix_age_s', s['last_fix_age_s'], 'pos_src', s['pos_source'])"; }
X='{"cmd":"cancel"}'; L='{"cmd":"load","kind":"goto","goal":{"x":0.71,"y":1.29}}'; OK='"ok":true'
echo "1 plan-preview to a free cell:"; has "$OK" $C cmd '{"cmd":"plan","goal":{"x":0.71,"y":1.29}}' 20
echo "2 plan-preview into unknown space (outside the room):"; has '"path":null' $C cmd '{"cmd":"plan","goal":{"x":5.0,"y":5.0}}' 20
echo "3 load while DISARMED in Manual (store only):"; has "$OK" $C cmd "$L"; is loaded; permits 0
echo "4 arm in Manual, then enter AutoNav -- must NOT start:"; px4 4 2; poll 1; px4 23 2; poll 2; is waiting_start; permits 0
echo "5 nav-start while PX4 in Manual is refused:"; px4 4 2; sleep 1; has px4_not_in_autonav start
echo "6 nav-start in AutoNav + armed:"; px4 23 2; sleep 1; has "$OK" start; poll 2; is running; permits +
[ "$(grep -c 'speed_limit: 0.3' $W/speed.log)" -ge 1 ] || bad "no 0.30 speed limit sent to Nav2"
echo "6b a Start with nothing in it, and one without a proven link:"; has guard_missing $C cmd '{"cmd":"start"}'
echo "7 PX4 leaves AutoNav (Hold):"; px4 4 2; sleep 1; is 'stopped px4_left_autonav resumable True'; permits 0
px4 23 2; poll 2; echo "   back in AutoNav (must NOT resume by itself):"; is 'waiting_start.*resumable True'; permits 0
echo "7b nav-start = continue the kept plan:"; has "$OK" start; poll 2; is running; permits +
echo "7c disarm while driving, re-arm in AutoNav: kept, no motion:"; px4 23 1; sleep 1; permits 0; px4 23 2; poll 2; is 'waiting_start.*resumable True'; permits 0
echo "7d nav-start, then nav-stop (plan kept):"; has "$OK" start; poll 2; permits +
has "$OK" $C cmd '{"cmd":"stop"}'; poll 2; is 'waiting_start operator_stop'; permits 0; has "$OK" $C cmd "$X"; is "aborted cancelled"
echo "8 load + start, then G-Control stops polling (link lost):"; $C cmd "$L" >/dev/null; has "$OK" start; poll 2; sleep 6.5
python3 -c "import json,sys; s=json.load(open('$NAV_SPOOL/status.json')); print('   status:', s['state'], s['reason']); sys.exit(s['state'] == 'running')" || bad "still running without G-Control"; permits 0
echo "9 mission load + start, then nav-cancel:"; has "$OK" $C cmd '{"cmd":"load","kind":"mission","name":"t","steps":[{"x":0.71,"y":1.29,"wait_s":5},{"x":-0.34,"y":-0.56}]}'
has "$OK" start; poll 2; is running; has "$OK" $C cmd "$X"; is "aborted cancelled"; permits 0
echo "10 malformed plan-preview start must not kill the manager:"; has '"ok":false' $C cmd '{"cmd":"plan","goal":{"x":0.71,"y":1.29},"start":{"x":1}}'; is "aborted cancelled"
echo "11 RTAB-Map runs but has NO match since it (re)started:"; fix restart; sleep 1.5; fix none; poll 1; want_loc False
$C cmd "$L" >/dev/null; has not_localised start; permits 0
echo "12 matches -> Start drives:"; fix ""; poll 4; want_loc True; has "$OK" start; poll 2; is running; permits +
echo "13 matches stop while driving -> stopped by 6.5 s (timing: safety_test.py):"; fix none; poll 6; sleep 0.5; want_loc False; is waiting_position; permits 0
echo "14 matches back -> holds, no motion until Start:"; fix ""; poll 4; want_loc True; is waiting_start; permits 0; has "$OK" start; poll 1; is running
echo "15 RTAB-Map restarts while driving -> stops at once:"; fix restart; sleep 1.5; want_loc False; is waiting_position; permits 0
echo "16 no /info at all -> refused:"; fix off; poll 4; want_loc False; $C cmd "$L" >/dev/null; has not_localised start; $C cmd "$X" >/dev/null; fix ""
echo "--- nav2 goal events:"; grep -E "Received goal|Goal canceled|cancel|Begin navigating|succeeded|aborted|Goal was canceled" $W/nav2.log | sed 's/\x1b\[[0-9;]*m//g' | cut -c1-140 | tail -14
echo "--- manager errors:"; grep -iE "error|traceback" $W/mgr.log && bad "manager errors"
[ $F = 0 ] && echo "ALL PASSED" || echo "$F FAILED"; exit $((F > 0))
