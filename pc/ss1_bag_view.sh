#!/bin/bash
# View a recorded SS1 bag: plays it (loop), decompresses the JPEG RGB, shows point cloud + image in rviz2.
# Runs on ROS_DOMAIN_ID 77 so it never mixes with a live device.  usage: ./ss1_bag_view.sh <bag_name|bag_dir> [rate=1.0]
B=$1; [ -d "$B" ] || B=$HOME/livo_ws/bags/$1; RATE=${2:-1.0}
set +u; source /opt/ros/humble/setup.bash; unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77
cd "$(dirname "$0")"
python3 $HOME/livo_ws/install/fast_livo/share/fast_livo/scripts/ss1_decompress.py > /tmp/ss1_bag_view_decompress.log 2>&1 & DP=$!
rviz2 -d ss1_bag_view.rviz > /tmp/ss1_bag_view_rviz.log 2>&1 & RP=$!
sleep 3
echo "playing $B at ${RATE}x (loop). Ctrl+C or close rviz to stop."
ros2 bag play "$B" --loop -r $RATE > /tmp/ss1_bag_view_play.log 2>&1 & PP=$!
wait $RP; kill $PP $DP 2>/dev/null
