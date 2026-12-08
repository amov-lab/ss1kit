#!/bin/bash
# S1: FAST-LIVO2 onboard, default onboard config (img_skip 2, image buffer 10) + map saving on
source ~/livo_ws/env.sh
mkdir -p ~/livo_ws/runs
cd ~/livo_ws
~/livo_ws/calib_sync.sh > ~/livo_ws/runs/onboard.log 2>&1   # this unit's own calibration (see calib_sync.sh)
~/.venvs/spirecv/bin/python -u ~/livo_ws/install/fast_livo/share/fast_livo/scripts/ss1_viz_relay.py 10 80 > ~/livo_ws/runs/viz_relay.log 2>&1 &
exec ros2 launch fast_livo mapping_ss1_onboard.launch.py save_map:=true >> ~/livo_ws/runs/onboard.log 2>&1
