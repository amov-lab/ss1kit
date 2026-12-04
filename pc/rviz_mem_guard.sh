#!/bin/bash
# Restart rviz2 (FAST-LIVO2 view) when its memory exceeds a limit; rviz accumulates clouds and can fill the PC's RAM.
# usage: ./rviz_mem_guard.sh [limit_MB=4000] [rviz_cfg name in fast_livo rviz_cfg, or absolute path]   (stop: pkill -f rviz_mem_guard)
LIM=${1:-4000}; CFG=${2:-fast_livo2.rviz}; [[ "$CFG" = /* ]] || CFG=$HOME/livo_ws/install/fast_livo/share/fast_livo/rviz_cfg/$CFG
set +u; source /opt/ros/humble/setup.bash; unset FASTRTPS_DEFAULT_PROFILES_FILE
while true; do
  P=$(pgrep -f "/opt/ros/humble/lib/rviz2/rviz2 -d $CFG" | head -1)
  if [ -n "$P" ]; then
    R=$(( $(awk '/VmRSS/{print $2}' /proc/$P/status 2>/dev/null || echo 0) / 1024 ))
    if [ "$R" -gt "$LIM" ]; then
      echo "$(date +%H:%M:%S) rviz $P RSS ${R} MB > ${LIM} MB -> restart"
      kill -INT $P; sleep 3; kill -9 $P 2>/dev/null; sleep 1
      setsid nohup /opt/ros/humble/lib/rviz2/rviz2 -d $CFG > /dev/null 2>&1 < /dev/null &
    fi
  fi
  sleep 10
done
