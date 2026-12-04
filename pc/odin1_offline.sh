#!/bin/bash
# FAST-LIVO2 offline on an Odin1 bag (from dual_record.sh). usage: odin1_offline.sh <bag_dir> <out_traj.txt>  (log: <out>.log)
source ~/livo_ws/env.sh; unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77;  # isolate from the live Odin1 driver (same topic names)
 cd ~/livo_ws; LOG=src/fast_livo2/Log; rm -f $LOG/result/odin1.txt
ros2 launch fast_livo mapping_odin1.launch.py use_rviz:=False decompress:=True > $2.log 2>&1 & LP=$!
sleep 6; ros2 bag play $1 --topics /odin1/cloud_raw /odin1/imu /odin1/image/compressed > /dev/null 2>&1; sleep 4
kill -INT $LP; for i in $(seq 30); do pgrep -f fastlivo_mapping >/dev/null || break; sleep 1; done; pkill -9 -f fastlivo_mapping; pkill -f ss1_decompress; wait 2>/dev/null
cp $LOG/result/odin1.txt $2; echo done
