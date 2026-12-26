#!/usr/bin/env bash
# OFFLINE test of the rover-map nav commands (ROVER_MAP_NAV_LOCAL=1) against an offline manager.
# ⚠️ Writes then DELETES house_map_v4 places/missions on ROZ-NAV2 (read-only otherwise).
set -u
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; set -u
D=$(dirname "$0"); W=${TMPDIR:-/tmp}/nav_manager_cli; rm -rf $W; mkdir -p $W; export NAV_SPOOL=$W/spool ROVER_MAP_NAV_LOCAL=1; pids=()
R=${ROVER_MAP:-/home/roz/bin/rover-map}
SRC=$(cd "$D/../.." && pwd); export PYTHONPATH=$SRC:$PYTHONPATH      # the code beside this test, not the installed one
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -9 -- "-$p" 2>/dev/null; done
            ssh roz@10.10.10.11 'rm -f ~/rover_data/maps/house_map_v4.places.json ~/rover_data/maps/house_map_v4.missions.json'; }
ssh roz@10.10.10.11 'cd ~/rover_data/maps && [ ! -e house_map_v4.places.json ] && [ ! -e house_map_v4.missions.json ]' ||
  { echo "house_map_v4 has places/missions on ROZ-NAV2: this test would overwrite them, not running"; exit 2; }
trap cleanup EXIT
echo "4 1" > $W/px4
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
for i in $(seq 90); do grep -q "Managed nodes are active" $W/nav2.log && break; sleep 1; done; sleep 4
setsid bash -c "while sleep 1; do cut -d' ' -f1 /proc/uptime > $NAV_SPOOL/keepalive; done" & pids+=($!)      # G-Control's proven link
# t <what> <regex the output must match> cmd...
F=0; t() { local w=$2 o; echo "== $1"; shift 2; o=$("$@" 2>&1); echo "   ${o:0:170}"
           grep -qE "$w" <<<"$o" || { echo "   ^^ FAIL: expected $w"; F=$((F + 1)); }; }
J() { $R nav-status | python3 -c "import json,sys; s=json.load(sys.stdin); p=s.get('plan') or s.get('job') or {}; print(json.dumps({'plan_id': p.get('plan_id') or 'none', 'stop_seq': s['stop_seq'], 'epoch': s['position']['epoch'], 'sha256': s['position']['reference_id']}))"; }
go() { J | $R nav-start; }                                  # as G-Control does
t "nav-status" '"state":"idle"' $R nav-status
t "plan-preview on the WRONG map" '"ok":false' bash -c "echo '{\"goal\":{\"x\":0.71,\"y\":1.29}}' | $R plan-preview house_map_v5"
t "plan-preview goal" '"ok":true' bash -c "echo '{\"goal\":{\"x\":0.71,\"y\":1.29}}' | $R plan-preview house_map_v4"
t "plan-preview by place, no places on v4" '"ok":false' bash -c "echo '{\"place\":\"p1\"}' | $R plan-preview house_map_v4"
SHA=$(python3 -c "import json;print(json.load(open('$HOME/map_export/house_map_v4/meta.json'))['result']['sha256'])")
echo "{\"map\":\"house_map_v4\",\"sha256\":\"$SHA\",\"places\":[{\"id\":\"p1\",\"name\":\"Far\",\"x\":0.71,\"y\":1.29,\"yaw\":null},{\"id\":\"p2\",\"name\":\"Start\",\"x\":-0.34,\"y\":-0.56,\"yaw\":0}]}" | $R places-put house_map_v4 >/dev/null
echo '{"map":"house_map_v4","missions":[{"id":"m1","name":"Loop","steps":[{"place":"p1","wait_s":3},{"place":"p2","wait_s":0}]}]}' | $R missions-put house_map_v4 >/dev/null
t "plan-preview by place (sha matches)" '"ok":true' bash -c "echo '{\"place\":\"p1\"}' | $R plan-preview house_map_v4"
t "goto-load (disarmed, store only)" '"ok":true' bash -c "echo '{\"place\":\"p1\"}' | $R goto-load house_map_v4"
t "nav-start with nothing on stdin -> refused" 'guard_missing' bash -c "$R nav-start </dev/null"
t "nav-start while PX4 not in AutoNav" 'px4_not_in_autonav' go
t "nav-cancel (drops the loaded plan)" '"ok":true' $R nav-cancel
echo "23 2" > $W/px4; sleep 1
t "mission-load m1" '"ok":true' bash -c "echo '{\"mission\":\"m1\"}' | $R mission-load house_map_v4"
t "nav-status (armed in AutoNav, not started)" '"state":"waiting_start"' $R nav-status
OLD=$(J); echo "   G-Control saw: $OLD"
t "nav-stop arrives FIRST (no job yet: no-op, but stop_seq moves)" '"ok":true' $R nav-stop
t "the OLDER guarded nav-start arrives after it -> stale_start" 'stale_start' bash -c "echo '$OLD' | $R nav-start"
NEW=$(J); WRONG=$(echo "$NEW" | python3 -c "import json,sys; d=json.load(sys.stdin); d['plan_id']='not-this-plan'; print(json.dumps(d))")
t "guarded nav-start, wrong plan_id -> plan_changed" 'plan_changed' bash -c "echo '$WRONG' | $R nav-start"
t "nav-watch: 2 heartbeats -> 2 status lines" 'waiting_start' bash -c "(echo hb; sleep 0.6; echo hb) | $R nav-watch | python3 -c \"import json,sys; [print(json.loads(l)['state'], json.loads(l)['stop_seq']) for l in sys.stdin]\""
t "guarded nav-start with current values -> drives" '"ok":true' bash -c "echo '$NEW' | $R nav-start"
t "nav-status" '"state":"running"' $R nav-status
t "nav-stop (keeps the job)" '"ok":true' $R nav-stop
t "nav-status after stop (waiting_start operator_stop resumable)" 'waiting_start operator_stop resumable True' bash -c "$R nav-status | python3 -c \"import json,sys; s=json.load(sys.stdin); print(s['state'], s['reason'], 'resumable', s['resumable'], 'step', s['job']['step'], s['job']['resume'])\""
t "nav-stop again (idempotent)" '"ok":true' $R nav-stop
t "nav-start (continue)" '"ok":true' go
t "goto-load while a mission runs" '"ok":false' bash -c "echo '{\"place\":\"p2\"}' | $R goto-load house_map_v4"
t "nav-cancel" '"ok":true' $R nav-cancel
t "unknown mission" '"ok":false' bash -c "echo '{\"mission\":\"zz\"}' | $R mission-load house_map_v4"
[ $F = 0 ] && echo "ALL PASSED" || echo "$F FAILED"; exit $((F > 0))
