#!/bin/bash
# PC integration test: backend serving the built frontend + accumulator + jpeg relay + bag replay (ROS domain 79)
# usage: pc/web_pc_test.sh [bag with /cloud_registered /aft_mapped_to_init /rgb_img]   (RATE=1.0 HOLD=120; open http://127.0.0.1:8765/)
set +u; source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=79; unset FASTRTPS_DEFAULT_PROFILES_FILE
T=${TMPDIR:-/tmp}/ss1_web_pc_test; mkdir -p $T; R=$(cd "$(dirname "$0")/../web" && pwd); B=$R/backend
VENV=${SS1WEB_VENV:-$HOME/SpaceSense1/web/venv-pc}   # Python venv with fastapi/uvicorn (see web/ss1/README.md)
rm -rf $B/static && cp -r $R/frontend/dist $B/static
export SS1_MAP_SNAP=$T/snap.bin SS1_LIVO_WS=$HOME/livo_ws; rm -f $T/snap.bin
python3 -u $B/ss1/ss1_map_accum.py 0.05 1.0 3000000 $T/snap.bin 2.0 > $T/accum.log 2>&1 & A=$!
python3 -u $HOME/livo_ws/src/fast_livo2/scripts/ss1_viz_relay.py 10 80 > $T/relay.log 2>&1 & RL=$!
(cd $B && exec $VENV/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8765 > $T/backend.log 2>&1) & U=$!
sleep 5; echo "ready: http://127.0.0.1:8765/"
ros2 bag play ${1:-$HOME/livo_ws/bags/raw_1202_201401/pc_fastlivo2} --topics /cloud_registered /aft_mapped_to_init /rgb_img -r ${RATE:-1.0} > $T/play.log 2>&1
echo "bag finished $(date +%T)"; sleep ${HOLD:-120}
kill -INT $U $A $RL 2>/dev/null; sleep 2; kill -9 $U $A $RL 2>/dev/null; wait 2>/dev/null; echo stopped
