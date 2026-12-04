#!/bin/bash
# [ss1] Fast DDS host id of the SS1 driver vs. a process started now (run as the ROS user, e.g. amov).
# Prints one line:  ok <id> | mismatch <driver id> <new id> | unknown <...>  (unknown: driver not publishing yet)
# Installed root-owned as /usr/local/lib/ss1/ss1_hostid_check.sh (used by ss1-dds-guard.service).
source /opt/ros/humble/setup.bash
python3 -c "
import rclpy, time
from std_msgs.msg import Empty
rclpy.init(); n = rclpy.create_node('ss1_dds_guard_probe'); p = n.create_publisher(Empty, '/ss1_dds_guard_probe', 1); t = time.time()
while time.time() - t < 10: rclpy.spin_once(n, timeout_sec=0.1)
" > /dev/null 2>&1 &
P=$!
sleep 5
d=$(timeout 15 ros2 topic info -v /ss1/camera1/lidar/point_cloud 2>/dev/null | grep -A6 'Node name: ss_camera' | grep GID | cut -c6-17 | head -1)
n=$(timeout 15 ros2 topic info -v /ss1_dds_guard_probe 2>/dev/null | grep GID | cut -c6-17 | head -1)
kill $P 2>/dev/null; wait $P 2>/dev/null
if [ -z "$d" ] || [ -z "$n" ]; then echo "unknown driver=${d:-none} new=${n:-none}"
elif [ "$d" = "$n" ]; then echo "ok $d"
else echo "mismatch $d $n"; fi
