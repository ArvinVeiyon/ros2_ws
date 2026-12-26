#!/usr/bin/env bash
# loc_auto.py as a whole: real node, fake sensors, stand-ins for rtabmap + manager. Domain 43, this computer only. ~50 s.
exec 9>/tmp/loc_tests.lock; flock 9      # one of the two at a time: loc_job looks for managers machine-wide
set -u; T=$(mktemp -d); H=$(cd "$(dirname "$0")" && pwd); R=$HOME
export ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR=$T/log
set +u; source /opt/ros/jazzy/setup.bash; source $R/ros2_ws/install/setup.bash; set -u
export HOME=$T LOC_DIR=$T/loc LOC_WS=$T/ws NAV_SPOOL=$T/spool LOC_RTABMAP=$T/fake_rtab LOC_PX4='echo PX4 1 0'      # disarmed: nobody restarts a position while PX4 is silent
B=$T/ws/install/rover_nav_manager/lib/rover_nav_manager; mkdir -p $T/spool $T/rover_data/{maps,field} $B $T/map_export/A
printf '#!/bin/bash\nexec 9>&-; echo "$@" > %s/args; exec sleep 300\n' $T > $T/fake_rtab
echo png > $T/map_export/A/A.png; S=$(sha256sum < $T/map_export/A/A.png | cut -d' ' -f1); echo finding > $T/state
printf '#!/bin/bash\nwhile :; do echo "{\\"position\\":{\\"state\\":\\"$(cat %s/state)\\",\\"reason\\":null,\\"map\\":\\"A\\",\\"reference_id\\":\\"%s\\",\\"x\\":1.0,\\"y\\":2.0,\\"yaw\\":0.5,\\"odom\\":[0,0,0]}}" > %s/spool/s.tmp; mv %s/spool/s.tmp %s/spool/status.json; sleep 0.5; done\n' $T $S $T $T $T > $B/nav_manager
chmod +x $T/fake_rtab $B/nav_manager
python3 - "$T" "$S" <<'P'
import hashlib,json,os,sqlite3,sys
t,s=sys.argv[1:]; d=t+'/rover_data/maps/A'
c=sqlite3.connect(d+'.db'); c.execute('create table Info(parameters)'); c.execute("insert into Info values('Kp/RoiRatios:0 0 0 0;Vis/RoiRatios:0 0 0 0')"); c.commit(); c.close()
st=os.stat(d+'.db'); open(t+'/rover_data/maps/.gcontrol_maps','w').write('A\n')
json.dump({'mode':'visicp','db_size':st.st_size,'operator_accepted_utc':'x','db_sha256':hashlib.sha256(open(d+'.db','rb').read()).hexdigest(),'runs':[{'test_bag':'t','accepted':100,'total':100}]},open(d+'.reloc.json','w'))
json.dump({'db_size':st.st_size,'db_mtime':int(st.st_mtime),'result':{'sha256':s}},open(t+'/map_export/A/meta.json','w'))
P
cat > $T/sensors.py <<'P'
import os,sys,rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as q
from sensor_msgs.msg import CameraInfo, LaserScan
rclpy.init(); n=rclpy.create_node('fake_sensors')
p=[n.create_publisher(CameraInfo,'/camera/color/camera_info',q),n.create_publisher(LaserScan,'/scan_lidar',q),n.create_publisher(Odometry,'/odom',10)]
def go():
    p[0].publish(CameraInfo()); p[1].publish(LaserScan())
    o=Odometry(); o.header.stamp=n.get_clock().now().to_msg()
    if os.path.exists(sys.argv[1]+'/clock_apart'): o.header.stamp.sec+=1440
    if os.path.exists(sys.argv[1]+'/wheels'): p[2].publish(o)
n.create_timer(0.1,go); rclpy.spin(n)
P
python3 $T/sensors.py $T 2>/dev/null & P1=$!; python3 $H/loc_auto.py >$T/auto.log 2>&1 & P2=$!
trap 'kill $P1 $P2; wait 2>/dev/null; python3 $H/loc_job.py stop >/dev/null; rm -rf "$T"' EXIT
F=0
want() { local o; for i in $(seq $1); do o=$(python3 $H/loc_job.py status); grep -qE "$2" <<<"$o" && { echo "ok   $3 (${i} s)"; return; }; sleep 1; done; echo "FAIL $3: $o"; tail -5 $T/auto.log; F=1; }
want 12 '"phase":"waiting_sensors","waiting_for":\["wheels"\]' 'names the missing wheels'
touch $T/clock_apart $T/wheels; want 12 '"phase":"waiting_sensors","waiting_for":\["clock"\]' 'clocks apart: waits, no search'
rm $T/clock_apart;         want 15 '"running":true.*"phase":"searching".*"trying":"A"' 'starts by itself when they come'
echo valid > $T/state;     want 6 '"state":"valid".*"phase":"valid".*"auto":true' 'valid'
echo invalid > $T/state;   want 6 '"phase":"lost"' 'lost'
echo valid > $T/state;     want 6 '"phase":"valid"' 'valid again'
pkill -9 -f "^/bin/bash $B/nav_manager"; want 15 '"running":true.*"phase":"valid"' 'back after a crash'
kill $P2; wait $P2 2>/dev/null; python3 $H/loc_auto.py >$T/auto.log 2>&1 & P2=$!
sleep 5; want 6 '"phase":"valid".*"auto":true' 'watcher restarted, position kept'
python3 $H/loc_job.py stop >/dev/null; sleep 4; want 4 '"running":false.*"reason":"operator_stop".*"phase":"not_running"' 'stays off after the operator stop'
python3 $H/loc_job.py here A 3 4 0.25 >/dev/null; want 15 '"phase":"valid".*"start_from":"operator"' 'starts again where the operator says'
grep -q 'initial_pose:=3.000 4.000 0 0 0 0.2500' $T/args && echo 'ok   from that position' || { echo "FAIL args: $(cat $T/args)"; F=1; }
sleep 3; python3 $H/loc_job.py here A 7 8 0.75 >/dev/null; sleep 2; want 15 '"phase":"valid".*"start_from":"operator"' 'operator corrects a position that was valid'
grep -q 'initial_pose:=7.000 8.000 0 0 0 0.7500' $T/args && echo 'ok   from the corrected place' || { echo "FAIL args: $(cat $T/args)"; F=1; }
sleep 2; python3 $H/loc_job.py hold building >/dev/null; want 6 '"reason":"building"' 'paused for a build'
python3 $H/loc_job.py release >/dev/null; want 15 '"phase":"valid".*"start_from":"last_place"' 'back from the last place'
grep -q 'initial_pose:=1.000 2.000 0 0 0 0.5000' $T/args && echo 'ok   the remembered one' || { echo "FAIL args: $(cat $T/args)"; F=1; }
kill $P2; wait $P2 2>/dev/null; python3 $H/loc_job.py stop >/dev/null; rm $T/loc/intent.json; echo finding > $T/state
sed -i 's/"boot": "[^"]*"/"boot": "before"/' $T/loc/place.json; python3 $H/loc_auto.py >$T/auto.log 2>&1 & P2=$!
want 15 '"phase":"searching".*"guess":{"map":"A","x":1.0,"y":2.0,"yaw":0.5},"start_from":null' 'after a power-off: only a guess'
grep -q initial_pose $T/args && { echo 'FAIL the guess was used'; F=1; } || echo 'ok   not used without the operator'
exit $F
