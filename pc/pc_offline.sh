#!/bin/bash
# Replay a recorded SS1 bag through FAST-LIVO2 on this PC (no compute limits), equivalent to the onboard config.
# Bags from ss1_record_start.sh ... 2 already keep every 2nd image -> img_skip 1 (= 10 Hz like onboard img_skip 2).
# Calibration (camera intrinsics, lidar->camera) is taken from the bag itself (bag_calib.py), so bags of any SS1 unit work.
# usage: ./pc_offline.sh <bag_name> [img_skip=1] [variant=offline] [rviz=False]     out: ~/livo_ws/runs/<bag>/<variant>/
NAME=$1; SKIP=${2:-1}; V=${3:-offline}; RVIZ=${4:-False}
WS=$HOME/livo_ws; OUT=$WS/runs/$NAME/$V; CFG=$WS/install/fast_livo/share/fast_livo/config; LOG=$WS/src/fast_livo2/Log
mkdir -p $OUT
sed -E "s/^(    common:)$/\1\n      img_skip: $SKIP\n      max_img_buffer: 10/" $CFG/ss1.yaml > $OUT/ss1_cfg_default.yaml
set +u; source $WS/env.sh; set -u;
# use the calibration of the SS1 that recorded the bag (camera intrinsics + lidar->camera from the bag)
python3 "$(dirname "$(readlink -f "$0")")/bag_calib.py" $WS/bags/$NAME $OUT/ss1_cfg_default.yaml $OUT/ss1_cfg.yaml $CFG/camera_ss1.yaml $OUT/camera_cfg.yaml
# optional experiment: EXTRINSIC_R="r11,r12,...,r33" overrides the lidar->IMU rotation (extrinsic_R)
if [ -n "${EXTRINSIC_R:-}" ]; then python3 - "$OUT/ss1_cfg.yaml" "$EXTRINSIC_R" <<'PY'
import sys, re
p, v = sys.argv[1], [float(x) for x in sys.argv[2].split(',')]; s = open(p).read()
s = re.sub(r'^      extrinsic_R: \[[^\]]*\]', '      extrinsic_R: [' + ', '.join(f'{x:.9f}' for x in v) + ']', s, count=1, flags=re.M)
open(p, 'w').write(s); print('extrinsic_R override:', v)
PY
fi
unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77; cd $WS
rm -f $LOG/result/ss1.txt $LOG/pcd/all_*_points.pcd
ros2 launch fast_livo mapping_ss1.launch.py use_rviz:=$RVIZ decompress:=True params_file:=$OUT/ss1_cfg.yaml camera_params_file:=$OUT/camera_cfg.yaml > $OUT/fastlivo.log 2>&1 & LP=$!
sleep 8
ros2 bag play $WS/bags/$NAME --topics /ss1/camera1/lidar/point_cloud /ss1/camera1/imu /ss1/camera1/color/image_raw/compressed > $OUT/play.log 2>&1
sleep 5; pkill -INT -f '[f]astlivo_mapping'
for i in $(seq 150); do grep -q "Downsampled point cloud data saved" $OUT/fastlivo.log && break; sleep 1; done
sleep 2; kill -INT $LP 2>/dev/null; sleep 2; pkill -9 -f '[f]astlivo_mapping'; pkill -f '[s]s1_decompress'; wait $LP 2>/dev/null
cp $LOG/result/ss1.txt $OUT/traj.txt; cp $LOG/pcd/all_downsampled_points.pcd $OUT/ 2>/dev/null
echo "$NAME/$V done: poses $(wc -l < $OUT/traj.txt), not synced $(grep -c 'not synced' $OUT/fastlivo.log)"
