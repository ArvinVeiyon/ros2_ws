#!/usr/bin/env bash
# Watch the SIMULATED drives live in Foxglove (desktop app -> Open connection -> Foxglove WebSocket).
#   tools/drive_view.sh start [scenario ...] | start ground | stop | status
# Separate from the rover: ROS domain 42, this computer only. The viewer can only look: no publishing, no services, no parameters.
set -u; D=$HOME/.cache/drive_view; W=$(cd "$(dirname "$0")/.." && pwd); PORT=8767; mkdir -p $D
up() { [ -f $D/$1 ] && kill -0 "$(cat $D/$1)" 2>/dev/null; }
stop() { local n i; for n in bridge sim; do up $n && kill -TERM "$(cat $D/$n)"; done
  for i in $(seq 20); do up sim || up bridge || break; sleep 0.5; done
  up sim && echo "the simulation does not stop: pid $(cat $D/sim)"; rm -f $D/bridge $D/sim; }
case "${1:-}" in
  stop) stop; echo stopped ;;
  status) up sim && echo "simulation runs" || echo "simulation off"; up bridge && echo "viewer port $PORT open" || echo "viewer port closed"; tail -n 3 $D/sim.log 2>/dev/null | cut -c1-200 ;;
  start) shift                                              # an open viewer stays connected: only the simulation is replaced
    up sim && kill -TERM "$(cat $D/sim)"; for i in $(seq 20); do up sim || break; sleep 0.5; done
    up sim && { echo "the old simulation does not stop: pid $(cat $D/sim)"; exit 1; }
    export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST VIEW=1 PYTHONUNBUFFERED=1
    set +u; source /opt/ros/jazzy/setup.bash; source $HOME/ros2_ws/install/setup.bash; set -u
    [ $# = 0 ] && set -- "large_room:1.5,-2.2,3.14:-0.8,-2.6" "box:1.5,-2.2,3.14:-0.8,-2.6:0.3,-2.4,0.15"
    [ "$1" = ground ] && { A="-0.985,-2.566,-0.179:0.98,-2.92"                  # holes, a low box, a table edge, a kerb across: found by a simulated Gemini
      set -- "pothole:$A:hole=0.0,-2.65,0.3,-2.35,0.08" "low_box:$A:thing=0.1,-2.70,0.25,-2.45,0,0.06" "table_edge:$A:thing=-0.05,-2.60,0.25,-2.2,0.70,0.73" "kerb_across:$A:thing=0.4,-4.5,0.45,-1.0,0,0.05:blocked"; }
    $HOME/bin/rover-map zones-get Trial_House > $D/zones.json
    setsid nice -n 10 python3 $W/src/rover_nav_manager/test/offline/drive_sim.py $HOME/map_export/Trial_House $D/zones.json "$@" > $D/sim.log 2>&1 < /dev/null & echo $! > $D/sim
    up bridge || { setsid nice -n 10 $(ros2 pkg prefix foxglove_bridge)/lib/foxglove_bridge/foxglove_bridge --ros-args -p port:=$PORT -p address:=0.0.0.0 -p capabilities:='[connectionGraph]' \
      -p topic_whitelist:="['/map','/nogo_mask','/plan','/scan_lidar','/sim/view','/tf','/tf_static','/local_costmap/costmap','/global_costmap/costmap','/odom','/cmd_vel','/ground_hazard_grid','/sim/gemini']" > $D/bridge.log 2>&1 < /dev/null & echo $! > $D/bridge; }
    sleep 25; $0 status ;;
  *) echo "usage: $0 start [scenario ...] | stop | status"; exit 2 ;;
esac
