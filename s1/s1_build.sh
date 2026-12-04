#!/bin/bash
# Build FAST-LIVO2 (SS1 port) on S1. Log: ~/livo_ws/build_s1.log
set -e
cd ~/livo_ws
echo "== Sophus $(date)"
[ -f deps/Sophus/build/libSophus.so ] || { mkdir -p deps/Sophus/build && cd deps/Sophus/build
cmake .. -DCMAKE_BUILD_TYPE=Release > /dev/null && make -j6 Sophus 2>&1 | tail -2; }
cd ~/livo_ws
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH=/usr/local:$CMAKE_PREFIX_PATH
echo "== colcon $(date)"
MAKEFLAGS=-j6 colcon build --base-paths src $COLCON_EXTRA --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DSophus_DIR=$HOME/livo_ws/deps/Sophus/build -DOpenCV_DIR=/usr/local/lib/cmake/opencv4 -DPCL_DIR=/usr/lib/aarch64-linux-gnu/cmake/pcl 2>&1 | tail -30
echo "== done $(date)"
