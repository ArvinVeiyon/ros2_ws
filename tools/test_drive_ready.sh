#!/usr/bin/env bash
# The whole chain OFFLINE (domain 42, localhost, throwaway HOME): loc_job.py -> real Nav2 + real manager + fake rover, on an exported map
# (needs ~/map_export/$MAP from `rover-map map-get`). Nothing reaches the rover. ~2 min.   tools/test_drive_ready.sh [map] [goal x y] [start x,y]
exec 9>/tmp/loc_tests.lock; flock 9
set -u; MAP=${1:-Trial_House}; GX=${2:-1.50}; GY=${3:--2.50}; export FAKE_INDOOR=1 FAKE_MAP=$MAP FAKE_START=${4:--0.50,-2.60}   # large room: in the small one Terra has no room to turn
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
T=$(mktemp -d); H=$(cd "$(dirname "$0")" && pwd); W=$(cd $H/.. && pwd); REAL=$HOME
set +u; source /opt/ros/jazzy/setup.bash; source $REAL/ros2_ws/install/setup.bash; set -u
export PYTHONPATH=$W/src/rover_nav_manager:$PYTHONPATH                              # the code beside this test
mkdir -p $T/spool $T/rover_data/{maps,field} $T/map_export/$MAP $T/ws/src $T/ws/install/rover_nav_manager/lib/rover_nav_manager
cp $REAL/map_export/$MAP/$MAP.{png,yaml} $T/map_export/$MAP/; sed -i 's/free_thresh: 0.25/free_thresh: 0.10/' $T/map_export/$MAP/$MAP.yaml; ln -s $W/src/rover_nav2 $W/src/rover_nav_manager $T/ws/src/
printf '#!/bin/bash\nexec 9>&-; exec python3 -c "from rover_nav_manager.node import main; main()" "$@"\n' > $T/ws/install/rover_nav_manager/lib/rover_nav_manager/nav_manager
printf '#!/bin/bash\nexec 9>&-; exec python3 %s %s\n' $W/src/rover_nav_manager/test/offline/fake_px4.py $T/px4 > $T/rtab
chmod +x $T/rtab $T/ws/install/rover_nav_manager/lib/rover_nav_manager/nav_manager
export ROVER_NAV2_CONFIG=$W/src/rover_nav2/config
export NAV2_CMD="ros2 launch $W/src/rover_nav2/launch/nav2_map_nav.launch.py"
export HOME=$T LOC_DIR=$T/loc LOC_WS=$T/ws NAV_SPOOL=$T/spool LOC_RTABMAP=$T/rtab LOC_DRIVE=$T/drive ROS_LOG_DIR=$T/roslog
echo "4 1" > $T/px4
python3 - "$T" $MAP "${ZONES:-}" <<'P'
import hashlib, json, os, sqlite3, sys
T, m, z = sys.argv[1:]; d = f'{T}/map_export/{m}'; db = f'{T}/rover_data/maps/{m}.db'
c = sqlite3.connect(db); c.execute('create table Info(parameters)'); c.execute("insert into Info values('Kp/RoiRatios:0 0 0 0;Vis/RoiRatios:0 0 0 0')"); c.commit()
h = lambda p: hashlib.sha256(open(p, 'rb').read()).hexdigest()
json.dump({'map': m, 'map_sha256': h(f'{d}/{m}.png'), 'zones': json.load(open(z))['zones'] if z else []}, open(f'{d}/nogo.json', 'w'))
json.dump({'operator_accepted_utc': 'x', 'db_sha256': h(db), 'accepted_revision': {'db_sha256': h(db), 'image_sha256': h(f'{d}/{m}.png'),
          'yaml_sha256': h(f'{d}/{m}.yaml'), 'zones_sha256': h(f'{d}/nogo.json')}}, open(f'{T}/rover_data/maps/{m}.reloc.json', 'w'))
P
F=0; L() { python3 $H/loc_job.py "$@"; }; C="python3 $REAL/codex-work/scripts/rover_map/nav_spool.py"
args() { echo $MAP $(sha256sum < $T/map_export/$MAP/$MAP.png | cut -d' ' -f1) $(stat -c '%s %Y' $T/rover_data/maps/$MAP.db); }
ok() { local w=$1 n=$2; shift 2; local o; o=$("$@" 2>&1); if grep -qE "$w" <<<"$o"; then echo "ok   $n"; else echo "FAIL $n: ${o:0:300}"; F=1; fi; }
st() { $C status | python3 -c "import json,sys; s=json.load(sys.stdin); print(s['state'], s.get('reason'), 'setup', s.get('setup_problem'), 'pos', s['position']['state'])"; }
beat() { cut -d' ' -f1 /proc/uptime > $NAV_SPOOL/keepalive; }
wait_for() { local i; for i in $(seq $2); do beat; st 2>/dev/null | grep -qE "$1" && return; sleep 1; done; }
start() { beat; sleep 0.3; $C cmd "$($C status | python3 -c "import json,sys; s=json.load(sys.stdin); p=s.get('plan') or s.get('job') or {}
print(json.dumps({'cmd':'start','plan_id':p.get('plan_id') or 'none','stop_seq':s['stop_seq'],'epoch':s['position']['epoch'],'sha256':s['position']['reference_id']}))")"; }
trap 'L stop >/dev/null; [ $F = 0 ] || { tail -n 25 $T/loc/nav2.log; tail -n 25 $T/loc/manager.log; }; rm -rf "$T"; exit $F' EXIT
echo "--- switch absent: display only"
ok '"running":true' 'starts' L start $(args); wait_for 'pos valid' 30
ok 'setup display_only pos valid' 'position is shown, Start is locked' st
[ -e $T/loc/nav2.log ] && { echo "FAIL Nav2 was started"; F=1; } || echo "ok   no Nav2"
L stop > /dev/null
echo "--- switch on, but the blocked areas changed after Accept"
touch $T/drive; cp $T/map_export/$MAP/nogo.json $T/nogo.ok; echo ' ' >> $T/map_export/$MAP/nogo.json
L start $(args) >/dev/null; wait_for 'pos valid' 30
ok 'setup display_only pos valid' 'position is shown, Start is locked' st
L stop > /dev/null; cp $T/nogo.ok $T/map_export/$MAP/nogo.json
echo "--- switch on, accepted map"
ok '"running":true' 'starts' L start $(args); wait_for 'setup None pos valid' 150
ok 'setup None pos valid' 'ready for a Start' st
for i in $(seq 60); do grep -q "Managed nodes are active" $T/loc/nav2.log && break; sleep 1; done; sleep 3
ok '"path":\[' 'route to the goal' $C cmd "{\"cmd\":\"plan\",\"goal\":{\"x\":$GX,\"y\":$GY}}" 20
ok '"ok":true' 'goal is loaded' $C cmd "{\"cmd\":\"load\",\"kind\":\"goto\",\"goal\":{\"x\":$GX,\"y\":$GY}}"
ok 'px4_not_in_autonav' 'Start in Manual is refused' start
echo "23 2" > $T/px4; sleep 1; ok 'floor_not_confirmed' 'Start without "Terra is on the floor" is refused' start; echo "4 1" > $T/px4; sleep 1
pid() { $C status | python3 -c "import json,sys; print(json.load(sys.stdin)['plan']['plan_id'])"; }
ok '"ok":true' 'Terra is on the floor' $C cmd "{\"cmd\":\"floor\",\"plan_id\":\"$(pid)\",\"on_floor\":true}"; sleep 3
echo "23 2" > $T/px4; sleep 1; (timeout 20 ros2 topic echo --csv /cmd_vel geometry_msgs/msg/Twist > $T/cmd.csv 2>/dev/null &)
sleep 3; ok '"ok":true' 'Start armed in AutoNav' start; for i in 1 2 3 4 5 6; do beat; sleep 0.7; done
ok '^running' 'running' st
python3 - $T/cmd.csv <<'P' || F=1
import sys
v = [tuple(map(float, l.split(','))) for l in open(sys.argv[1]) if l.count(',') == 5]; f = [x[0] for x in v]
good = f and 0.05 < max(f) <= 0.151 and min(f) >= 0
print('ok  ' if good else 'FAIL', f'Nav2 drives: {len(v)} commands, {min(f, default=0):.2f} to {max(f, default=0):.2f} m/s, never backwards, at most 0.15'); sys.exit(not good)
P
ok '"ok":true' 'Stop' $C cmd '{"cmd":"stop"}'; sleep 1; ok 'waiting_start operator_stop' 'stands, plan kept' st
echo "--- a Nav2 server dies"
pkill -9 -g $(python3 -c "import json;print(json.load(open('$T/loc/job.json'))['procs']['nav2'][0])") planner_server; sleep 4
ok 'died: nav2' 'the job reports it (loc_auto starts it again)' L status
ok '"was_running":true' 'stops' L stop; sleep 1
n=$(pgrep -g 0 -c controller_serv); [ "$n" = 0 ] && echo "ok   nothing left" || { echo "FAIL left: $n"; F=1; }
