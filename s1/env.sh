# S1: source ~/livo_ws/env.sh   (ROS2 Humble + FAST-LIVO2 SS1 port)
source /opt/ros/humble/setup.bash
source ~/livo_ws/install/setup.bash
export LD_LIBRARY_PATH=$HOME/livo_ws/deps/Sophus/build:/usr/local/lib:$LD_LIBRARY_PATH
