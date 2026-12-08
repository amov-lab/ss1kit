#!/bin/bash
# S1: FAST-LIVO2 onboard with the PC parameters (img_skip 1, map saving on); image buffer capped at 10 for safety
source ~/livo_ws/env.sh
mkdir -p ~/livo_ws/runs
cd ~/livo_ws
~/livo_ws/calib_sync.sh > ~/livo_ws/runs/onboard.log 2>&1   # this unit's own calibration (see calib_sync.sh)
~/.venvs/spirecv/bin/python -u ~/livo_ws/install/fast_livo/share/fast_livo/scripts/ss1_viz_relay.py 10 80 > ~/livo_ws/runs/viz_relay.log 2>&1 &
exec ros2 launch fast_livo mapping_ss1_onboard.launch.py img_skip:=1 save_map:=true max_img_buffer:=10 >> ~/livo_ws/runs/onboard.log 2>&1
