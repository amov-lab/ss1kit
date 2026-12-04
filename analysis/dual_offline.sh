#!/bin/bash
# FAST-LIVO2 offline on both bags of a dual recording (dual_record.sh), same algorithm parameters.
# usage: ./dual_offline.sh <name>   (bags: ~/livo_ws/bags/<name>/{ss1,odin1})
# out:   ~/livo_ws/runs/<name>/{ss1,odin1}/{traj.txt, all_*_points.pcd, fastlivo.log}
NAME=$1; WS=$HOME/livo_ws; BAG=$WS/bags/$NAME; OUT=$WS/runs/$NAME; LOG=$WS/src/fast_livo2/Log
set +u; source $WS/env.sh; set -u
unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77   # isolated from any live driver (same topic names)
cd $WS
run() {  # dev launch result_name topics...
  local dev=$1 launch=$2 res=$3; shift 3
  mkdir -p $OUT/$dev; rm -f $LOG/result/$res.txt $LOG/pcd/all_*_points.pcd
  echo "== $dev  $(date +%H:%M:%S)"
  ros2 launch fast_livo $launch use_rviz:=False decompress:=True > $OUT/$dev/fastlivo.log 2>&1 & local LP=$!
  sleep 8
  ros2 bag play $BAG/$dev --topics "$@" > $OUT/$dev/play.log 2>&1
  sleep 5
  pkill -INT -f '[f]astlivo_mapping'
  for i in $(seq 120); do grep -q "Downsampled point cloud data saved" $OUT/$dev/fastlivo.log && break; sleep 1; done
  sleep 2; kill -INT $LP 2>/dev/null; sleep 2
  pkill -9 -f '[f]astlivo_mapping'; pkill -f '[s]s1_decompress'; wait $LP 2>/dev/null
  cp $LOG/result/$res.txt $OUT/$dev/traj.txt; cp $LOG/pcd/all_*_points.pcd $OUT/$dev/
  echo "   not synced: $(grep -c 'not synced' $OUT/$dev/fastlivo.log)  poses: $(wc -l < $OUT/$dev/traj.txt)"
}
run ss1 mapping_ss1.launch.py ss1 /ss1/camera1/lidar/point_cloud /ss1/camera1/imu /ss1/camera1/color/image_raw/compressed
run odin1 mapping_odin1.launch.py odin1 /odin1/cloud_raw /odin1/imu /odin1/image/compressed
ls -la $OUT/*
