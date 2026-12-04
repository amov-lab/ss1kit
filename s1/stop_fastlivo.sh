#!/bin/bash
# S1: stop FAST-LIVO2 (SIGINT -> map saved to ~/livo_ws/src/fast_livo2/Log/pcd/) and the viz relay
pkill -INT -f "[b]in/ros2 launch fast_livo"
pkill -f "[s]s1_viz_relay.py"
for i in $(seq 1 30); do pgrep -f "[f]astlivo_mapping" > /dev/null || break; sleep 1; done
grep -E "saved to" ~/livo_ws/runs/onboard.log | tail -2
