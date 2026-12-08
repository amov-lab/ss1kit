#!/usr/bin/env bash
export SS1_RECORDER="$(dirname "$(readlink -f "$0")")/../s1/ss1_record_bag.py"   # uploaded to S1 before each recording
# Start an SS1-only raw recording on S1 (cloud, IMU, JPEG RGB, calibration) that runs until ./ss1_record_stop.sh (max MAXDUR s).
# usage: ./ss1_record_start.sh [name=ss1_<stamp>] [max_s=600] [img_every=1] [algo=0] [all=0]
#   all 1 = every driver topic too (depth/amp images, depth camera_info, all extrinsics, calibration snapshot);
#           the recorder then runs at nice 10 so FAST-LIVO2 keeps priority
#   img_every 2 = every 2nd RGB frame (~half the JPEG CPU); algo 1 = also record FAST-LIVO2 outputs (odometry, registered cloud, tf)
set -eu
cd "$(dirname "$0")"
NAME=${1:-ss1_$(date +%m%d_%H%M%S)}; MAXDUR=${2:-600}; IMG_EVERY=${3:-1}; ALGO=${4:-0}; ALL=${5:-0}; PIN=''; [ "$ALL" = 1 ] && PIN='nice -n 10'
mkdir -p "$HOME/livo_ws/bags"
python3 - <<PY
import os, paramiko;c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy());c.connect(os.environ.get('SS1_HOST', '192.168.166.10'),username=os.environ.get('SS1_USER', 'amov'),password=os.environ.get('SS1_PASS', 'amov'),look_for_keys=False,allow_agent=False,timeout=10)
c.open_sftp().put(os.environ['SS1_RECORDER'],'/home/amov/ss1_record_bag.py')
c.exec_command('rm -f /home/amov/bags/${NAME}.stop; mkdir -p /home/amov/bags; source /opt/ros/humble/setup.bash; source /home/amov/spacesense_ros_driver/install/setup.bash; cd /home/amov; setsid nohup $PIN ~/.venvs/spirecv/bin/python -u ss1_record_bag.py $MAXDUR /home/amov/bags/${NAME} 90 $IMG_EVERY $ALGO $ALL > /home/amov/bags/${NAME}.log 2>&1 < /dev/null &')
PY
echo "$NAME" > "$HOME/livo_ws/bags/.ss1_recording"
sleep 6; echo "recording $NAME (img_every $IMG_EVERY, algo $ALGO, all $ALL) since $(date +%H:%M:%S) (max ${MAXDUR}s); stop with ./ss1_record_stop.sh"
