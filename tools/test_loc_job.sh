#!/usr/bin/env bash
# loc_job.py with REAL processes but stand-ins for rtabmap and the manager, in a throwaway HOME. Offline, ~40 s.
exec 9>/tmp/loc_tests.lock; flock 9      # one of the two at a time: loc_job looks for managers machine-wide
set -u; T=$(mktemp -d); H=$(cd "$(dirname "$0")" && pwd); export HOME=$T LOC_DIR=$T/loc LOC_WS=$T/ws NAV_SPOOL=$T/spool LOC_RTABMAP=$T/fake_rtab LOC_PX4='echo PX4 1 0'
mkdir -p $T/spool $T/rover_data/{maps,field} $T/ws/install/rover_nav_manager/lib/rover_nav_manager
printf '#!/bin/bash\nexec 9>&-; exec sleep 300\n' | tee $T/fake_rtab > $T/ws/install/rover_nav_manager/lib/rover_nav_manager/nav_manager
chmod +x $T/fake_rtab $T/ws/install/rover_nav_manager/lib/rover_nav_manager/nav_manager
for m in A B; do mkdir -p $T/map_export/$m; echo $m > $T/map_export/$m/$m.png
python3 -c "import sqlite3;c=sqlite3.connect('$T/rover_data/maps/$m.db');c.execute('create table Info(parameters)');c.execute(\"insert into Info values('Kp/RoiRatios:0 0 0 0;Vis/RoiRatios:0 0 0 0')\");c.commit()"; done
F=0; L() { python3 $H/loc_job.py "$@"; }
args() { echo $1 $(sha256sum < $T/map_export/$1/$1.png | cut -d' ' -f1) $(stat -c '%s %Y' $T/rover_data/maps/$1.db); }
ok() { local w=$1 n=$2; shift 2; local o; o=$("$@" 2>&1); if grep -qE "$w" <<<"$o"; then echo "ok   $n"; else echo "FAIL $n: $o"; F=1; fi; }
gen() { python3 -c "import json;print(json.load(open('$T/loc/intent.json')).get('gen'))" 2>/dev/null || echo None; }
trap 'L stop >/dev/null; rm -rf "$T"' EXIT
ok '"phase":"not_running"' 'nothing yet' L status
ok '"running":true' 'auto-start' L auto-start $(args A) None
ok '"running":true,"map":null.*"phase":"searching".*"trying":"A"' 'status searching' L status
ok '"already":true' 'operator starts the same map' L start $(args A)
ok 'intent_changed' 'late auto-stop is refused' L auto-stop None
st() { python3 -c "import json,time;json.dump({'stamp_utc':time.time(),'state':'$1','px4':{'armed':$2,'autonav':$2},'px4_disarmed':not $2},open('$T/spool/status.json','w'))"; }
st idle True; ok 'disarm_first' 'no other map while armed in AutoNav' L start $(args B)
st running True; ok 'disarm_first' '  or while a goal is driven' L start $(args B)
st idle False; sed -i 's/"stamp_utc": [0-9.]*/"stamp_utc": 1/' $T/spool/status.json      # the manager is silent from here on: PX4 is asked
LOC_PX4='echo PX4 2 23' ok 'disarm_first' 'manager silent, PX4 armed in AutoNav' L start $(args B)
LOC_PX4='echo PX4 2 4' ok 'disarm_first' '  or armed in Hold' L start $(args B)
LOC_PX4='true' ok 'px4_unknown' '  or PX4 says nothing' L start $(args B)
rm $T/spool/status.json; LOC_PX4='true' ok 'px4_unknown' '  or no status file at all' L start $(args B)
ok 'px4_unknown|disarm_first' '  nor does the automatic switch stop it' env LOC_PX4=true python3 $H/loc_job.py auto-stop $(gen)
LOC_PX4='true' ok '"running":true' '  the old job still runs' L status
ok '"map":"B"' 'another map replaces it' L start $(args B)
echo $$ > $T/rover_data/field/.recorder.pid
ok 'recording_running' 'refused while recording' L start $(args A)
ok '"manual".*"B"' '  and the earlier wish stands' cat $T/loc/intent.json
rm $T/rover_data/field/.recorder.pid
ok '"was_running":true' 'hold stops it' L hold recording
ok '"busy"' 'no auto-start during the hold' L auto-start $(args B) $(gen)
ok '"ok":true' 'release' L release
ok '"running":true' 'and it can come back' L auto-start $(args B) $(gen)
pkill -9 -g $(python3 -c "import json;print(json.load(open('$T/loc/job.json'))['procs']['rtabmap'][0])")
ok 'died: rtabmap' 'crash is reported' L status
ok '"was_running":true' 'operator stop' L stop
ok '"mode": "off"' '  remembered' cat $T/loc/intent.json
[ -z "$(ls $T/loc/*.db 2>/dev/null)" ] && echo "ok   map copy removed" || { echo "FAIL copy left"; F=1; }
exit $F
