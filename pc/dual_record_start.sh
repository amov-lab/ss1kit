#!/usr/bin/env bash
export SS1_RECORDER="$(dirname "$(readlink -f "$0")")/../s1/ss1_record_bag.py"   # uploaded to S1 before each recording
# Start a dual recording (SS1 on S1 + Odin1 on this PC) that runs until ./dual_record_stop.sh (max MAXDUR s).
# Needs the SS1 driver on S1 and the Odin1 driver (host_sdk_sample) on this PC.  usage: ./dual_record_start.sh [name] [max_s=600]
set -eu
cd "$(dirname "$0")"
NAME=${1:-dual_$(date +%m%d_%H%M%S)}; MAXDUR=${2:-600}
WS=$HOME/livo_ws; OUT=$WS/bags/$NAME; mkdir -p "$OUT"
set +u; source /opt/ros/humble/setup.bash; set -u; unset FASTRTPS_DEFAULT_PROFILES_FILE
[ "$(timeout 5 ros2 topic list 2>/dev/null | grep -c '^/odin1/cloud_raw$' || true)" = 1 ] || { echo "Odin1 driver not running"; exit 1; }
python3 - <<PY
import os, paramiko;c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy());c.connect(os.environ.get('SS1_HOST', '192.168.166.10'),username=os.environ.get('SS1_USER', 'amov'),password=os.environ.get('SS1_PASS', 'amov'),look_for_keys=False,allow_agent=False,timeout=10)
c.open_sftp().put(os.environ['SS1_RECORDER'],'/home/amov/ss1_record_bag.py')
c.exec_command('rm -f /home/amov/bags/${NAME}_ss1.stop; mkdir -p /home/amov/bags; source /opt/ros/humble/setup.bash; cd /home/amov; setsid nohup ~/.venvs/spirecv/bin/python -u ss1_record_bag.py $MAXDUR /home/amov/bags/${NAME}_ss1 90 > /home/amov/bags/${NAME}_ss1.log 2>&1 < /dev/null &')
PY
setsid nohup ros2 bag record -s sqlite3 -o "$OUT/odin1" --qos-profile-overrides-path "$HOME/ros2_ws/src/odin_ros_driver/script/rosbag2_qos.yaml" \
  /odin1/cloud_raw /odin1/imu /odin1/image/compressed /odin1/odometry > "$OUT/odin1_record.log" 2>&1 < /dev/null &
echo "$NAME" > "$WS/bags/.dual_recording"
sleep 3; echo "recording $NAME since $(date +%H:%M:%S) (max ${MAXDUR}s); stop with ./dual_record_stop.sh"
