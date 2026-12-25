#!/bin/bash
# Adds the simulated rover to the COPY in ~/sim/px4 and builds it. Flight code (src/) stays as it is.
set -e
cd ~/sim/px4; S=~/sim/scripts; A=ROMFS/px4fmu_common/init.d-posix
cp $S/10099_sihsim_rover_terra $A/airframes/; chmod +x $A/airframes/10099_sihsim_rover_terra
grep -q 10099 $A/airframes/CMakeLists.txt || sed -i '/10045_sihsim_rover_ackermann/a\	10099_sihsim_rover_terra' $A/airframes/CMakeLists.txt
printf '#!/bin/sh\n# no MAVLink: a simulated rover must never show up in G-Control\n' > $A/px4-rc.mavlink
B=boards/px4/sitl/default.px4board
sed -i -E '/(SIMULATION_GZ_|ROVER_ACKERMANN|ROVER_MECANUM|FW_|VTOL|MC_NN|UUV_|SPACECRAFT|ZENOH|EXAMPLES|DRIVERS_GPS|SEPTENTRIO|TFLITE|JSBSIM)/d' $B
for d in src/modules/commander src/modules/rover_differential src/modules/uxrce_dds_client; do diff -rq $d ~/apps/PX4-Autopilot/$d; done
export PATH=~/sim/venv/bin:$PATH; unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export GIT_SUBMODULES_ARE_EVIL=1   # same submodule versions as the firmware folder
nice -n 19 cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default -DPython3_EXECUTABLE=$HOME/sim/venv/bin/python -DPYTHON_EXECUTABLE=$HOME/sim/venv/bin/python
nice -n 19 ninja -C build/px4_sitl_default -j3 -k 5 px4
