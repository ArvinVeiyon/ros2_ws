#!/bin/bash
# Before the first self-driven goal (12-26): build in ~/sim, unit tests, the new stop cases, then drives with loops, a U-turn and a return. Offline, ~15 min.
# Alone on this computer: no other simulation or build beside it.
cd ~/.cache/ros2_ws_dev; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; S=$HOME/sim/logs
echo "== build"; nice colcon --log-base ~/sim/ros/log build --base-paths src/autonav_mode --build-base ~/sim/ros/build --install-base ~/sim/ros/install --cmake-args -DBUILD_TESTING=ON > $S/build.txt 2>&1; grep -E "error|Failed|Summary|warning" $S/build.txt
for t in disarm_guard speed_guard position_wait motion_permit; do ~/sim/ros/build/autonav_mode/test_$t 2>&1 | grep -E "FAILED|PASSED|Failure"; done
export PYTHONPATH=$PWD/src/rover_nav_manager:$PYTHONPATH      # the code of this branch, not the installed one
cp src/autonav_mode/test/sitl/*.py ~/sim/scripts/
echo "== new cases"; nice python3 src/autonav_mode/test/sitl/bridge_test.py unused too_fast backwards_cmd rolls_back no_stop stop_button stop_manual stop_kill 2>&1 | grep -E "^(PASS|FAIL)|Error"
echo "== drives"; export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Z=$HOME/sim/zones_Trial_House.json      # the areas Terra may not enter; fresh copy: scp roz@10.10.10.11:map_export/Trial_House/nogo.json $Z
nice python3 src/rover_nav_manager/test/offline/drive_sim.py ~/map_export/Trial_House $Z \
 "straight_2m_from_here:-0.985,-2.566,-0.179:0.98,-2.92" \
 "out_and_back:-0.985,-2.566,-0.179:0.9,-2.8;-0.9,-2.55" \
 "goal_behind_uturn:0.6,-2.6,0:-0.8,-2.6" \
 "circle_left:0.7,-3.2,0:1.2,-2.7;0.7,-2.2;0.2,-2.7;0.7,-3.2" \
 "circle_right:0.7,-2.2,0:1.2,-2.7;0.7,-3.2;0.2,-2.7;0.7,-2.2" \
 "out_and_back_boxes:-0.985,-2.566,-0.179:1.4,-2.5;-0.9,-2.55:0.3,-2.3,0.10" \
 > $S/drives.txt 2>&1; grep -E "^(PASS|FAIL)|Error|logs" $S/drives.txt | sed 's/ track .*//'
echo "== end"
