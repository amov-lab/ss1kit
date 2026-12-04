#!/bin/bash
# Odin1 built-in mapping (SLAM mode, loop closure) + accumulated-map rviz view (+ optional recording).
# usage: ./odin1_slam_start.sh [record=1] [voxel_m=0.02]     stop: ./odin1_slam_stop.sh [save_map=1]
REC=${1:-1}; VOX=${2:-0.02}
OCFG=$HOME/ros2_ws/src/odin_ros_driver/config/control_command.yaml      # custom_map_mode 1 (SLAM); the installed copy is 0
K=$(dirname "$(readlink -f "$0")"); RCFG=$K/odin1_map_accum.rviz; D=$HOME/livo_ws/runs/odin1_slam; mkdir -p $D; cd $D
set +u; source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; unset FASTRTPS_DEFAULT_PROFILES_FILE
lsusb | grep -q 2207:0019 || { echo "Odin1 not found on USB"; exit 1; }
setsid nohup ros2 launch odin_ros_driver odin1_ros2.launch.py config_file:=$OCFG rviz_config:=$RCFG > launch.log 2>&1 < /dev/null &
for i in $(seq 40); do grep -q "streams activated" launch.log && break; sleep 1; done
grep -q "streams activated" launch.log || { echo "driver did not start"; tail -5 launch.log; exit 1; }
echo "driver up: $(grep -m1 -o 'SLAM mode\|Odometry mode' launch.log)"
setsid nohup python3 -u $K/odin1_map_accum.py $VOX 1.0 > accum.log 2>&1 < /dev/null &
setsid nohup $K/rviz_mem_guard.sh 4000 $RCFG > rviz_guard.log 2>&1 < /dev/null &
if [ "$REC" = 1 ]; then
  sleep 2; N=odin_slam_$(date +%m%d_%H%M%S); OUT=$HOME/livo_ws/bags/$N; mkdir -p $OUT; echo $N > $HOME/livo_ws/bags/.odin_recording
  setsid nohup ros2 bag record -s sqlite3 -o $OUT/odin1 --qos-profile-overrides-path $HOME/ros2_ws/src/odin_ros_driver/script/rosbag2_qos.yaml \
    /odin1/cloud_raw /odin1/imu /odin1/image/compressed /odin1/odometry /odin1/odometry_highfreq /odin1/cloud_slam /tf /tf_static > $OUT/odin1_record.log 2>&1 < /dev/null &
  sleep 6; echo "recording $N since $(date +%H:%M:%S -d '-6 sec'); subscribed: $(grep -c 'Subscribed to topic' $OUT/odin1_record.log)"
fi
