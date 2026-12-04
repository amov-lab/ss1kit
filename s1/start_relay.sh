#!/bin/bash
# S1: start the SS1 live relay as three single-threaded processes (IMU, cloud, image) so neither the image nor the
# cloud work can delay the others (no shared Python GIL / executor).
# args (passed to all): mode=raw|jpeg scale=0.5 cloud_step=N img_every=N q=90   (default mode=raw for gigabit)
# Stop: pkill -INT -f ss1_live_relay
source /opt/ros/humble/setup.bash
cd /home/amov
ARGS=("${@:-mode=raw}")
PY=~/.venvs/spirecv/bin/python
PIDS=()
for p in imu cloud img; do
  $PY -u ss1_live_relay.py part=$p "${ARGS[@]}" &
  PIDS+=($!)
done
trap 'kill -INT "${PIDS[@]}" 2>/dev/null' INT TERM
wait "${PIDS[@]}"
