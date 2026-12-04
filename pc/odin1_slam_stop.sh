#!/bin/bash
# Stop what odin1_slam_start.sh started. Saves Odin1's map first (save_map=1), stops recording, then all programs.
SAVE=${1:-1}; D=$HOME/livo_ws/runs/odin1_slam
if [ "$SAVE" = 1 ]; then
  MD=$(ls -dt $HOME/ros2_ws/src/odin_ros_driver/map/*/ | head -1); B=$(ls $MD | wc -l)
  (cd $HOME/ros2_ws/src/odin_ros_driver && ./set_param.sh save_map 1 > /dev/null)
  for i in $(seq 60); do grep -q "Map transfer completed" $D/launch.log && [ $(ls $MD | wc -l) -gt $B ] && break; sleep 2; done
  echo "map: $(ls -t $MD | head -1) in $MD"
fi
if [ -f $HOME/livo_ws/bags/.odin_recording ]; then
  N=$(cat $HOME/livo_ws/bags/.odin_recording); OUT=$HOME/livo_ws/bags/$N
  pkill -INT -f "ros2 bag record -s sqlite3 -o $OUT/odin[1]"; for i in $(seq 30); do pgrep -f "ros2 bag record -s sqlite3 -o $OUT/odin[1]" > /dev/null || break; sleep 1; done
  rm -f $HOME/livo_ws/bags/.odin_recording; echo "$N" > /tmp/last_odin_slam
  set +u; source /opt/ros/humble/setup.bash; ros2 bag info $OUT/odin1 | grep -E "Duration|Count"; du -sh $OUT
fi
pkill -f "rviz_mem_[g]uard"; pkill -INT -f "odin1_map_[a]ccum.py"; pkill -INT -f "odin1_ros2.launch.p[y]"; sleep 5
pkill -9 -f "lib/odin_ros_driver/host_sdk_sampl[e]"; pkill -9 -f "image_overlay_nod[e]"; pkill -9 -f "pcd2depth_ros2_nod[e]"
pkill -9 -f "/opt/ros/humble/lib/rviz2/rviz[2]"; pkill -9 -f "odin1_map_[a]ccum.py"; pkill -9 -f "odin1_ros2.launch.p[y]"; sleep 1
pgrep -af "host_sdk_sampl[e]|image_overlay_nod[e]|pcd2depth_ros2_nod[e]|lib/rviz2/rviz[2]|odin1_map_[a]ccum|rviz_mem_[g]uard|bag recor[d]" || echo PC-clean
