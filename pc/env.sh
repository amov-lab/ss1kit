# source ~/livo_ws/env.sh   -- ROS2 Humble + FAST-LIVO2 (SS1) workspace
source /opt/ros/humble/setup.bash
source ~/livo_ws/install/setup.bash
export LD_LIBRARY_PATH=$HOME/livo_ws/deps/Sophus/build:$LD_LIBRARY_PATH
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/livo_ws/fastdds_ss1.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
