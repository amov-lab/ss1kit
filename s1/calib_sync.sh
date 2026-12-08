#!/bin/bash
# S1: make the FAST-LIVO2 config use THIS unit's calibration (camera intrinsics, lidar->camera extrinsic, driver TF
# attachment), read from the SS1 driver. Rewrites the config only when it differs (backups *.bak_<time>), so a system
# image cloned from one unit works on every unit. Called by start_fastlivo*.sh and the web console before each start.
# Never blocks a start: on failure (driver not publishing yet) the existing config is used and a warning is printed.
G=~/ss1_calib_gen.py
[ -f "$G" ] || { echo "[calib_sync] $G missing - using the existing config"; exit 0; }
source /opt/ros/humble/setup.bash
OUT=$(timeout 30 python3 "$G" --if-changed 2>&1); RC=$?
echo "$OUT" | sed 's/^/[calib_sync] /' | grep -E "camera_info|lidar_to_color|unchanged|written|ERROR" | head -6
[ $RC -eq 0 ] || echo "[calib_sync] WARNING: calibration not refreshed (rc $RC) - using the existing config"
{ date '+%F %T'; echo "$OUT"; } >> ~/livo_ws/runs/calib_sync.log 2>/dev/null
exit 0
