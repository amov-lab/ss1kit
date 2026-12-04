#!/bin/bash
# Replay one SS1 bag through FAST-LIVO2 offline with the ONBOARD config (img_skip 2, image buffer 10) and the PC config
# (every image), to tell whether a drift seen onboard comes from the data/motion or from running on S1.
# usage: ./ss1_offline_ab.sh <bag_name>   (bag: ~/livo_ws/bags/<name>; out: ~/livo_ws/runs/<name>/{onboard_cfg,pc_cfg}/)
NAME=$1; WS=$HOME/livo_ws; BAG=$WS/bags/$NAME; OUT=$WS/runs/$NAME; LOG=$WS/src/fast_livo2/Log
CFG=$WS/install/fast_livo/share/fast_livo/config
set +u; source $WS/env.sh; set -u
unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77
mkdir -p $OUT; cd $WS
# onboard config = ss1.yaml + the overrides mapping_ss1_onboard.launch.py applies
sed -E 's/^(    common:)$/\1\n      img_skip: 2\n      max_img_buffer: 10/' $CFG/ss1.yaml > $OUT/ss1_onboard_cfg.yaml
grep -q "img_skip: 2" $OUT/ss1_onboard_cfg.yaml || { echo "could not build onboard config"; exit 1; }
for v in onboard_cfg pc_cfg; do
  P=$CFG/ss1.yaml; [ $v = onboard_cfg ] && P=$OUT/ss1_onboard_cfg.yaml
  mkdir -p $OUT/$v; rm -f $LOG/result/ss1.txt $LOG/pcd/all_*_points.pcd
  echo "== $v  $(date +%H:%M:%S)"
  ros2 launch fast_livo mapping_ss1.launch.py use_rviz:=False decompress:=True params_file:=$P > $OUT/$v/fastlivo.log 2>&1 & LP=$!
  sleep 8
  ros2 bag play $BAG --topics /ss1/camera1/lidar/point_cloud /ss1/camera1/imu /ss1/camera1/color/image_raw/compressed > $OUT/$v/play.log 2>&1
  sleep 5; pkill -INT -f '[f]astlivo_mapping'
  for i in $(seq 120); do grep -q "Downsampled point cloud data saved" $OUT/$v/fastlivo.log && break; sleep 1; done
  sleep 2; kill -INT $LP 2>/dev/null; sleep 2; pkill -9 -f '[f]astlivo_mapping'; pkill -f '[s]s1_decompress'; wait $LP 2>/dev/null
  cp $LOG/result/ss1.txt $OUT/$v/traj.txt; cp $LOG/pcd/all_downsampled_points.pcd $OUT/$v/ 2>/dev/null
  echo "   poses $(wc -l < $OUT/$v/traj.txt), not synced $(grep -c 'not synced' $OUT/$v/fastlivo.log), img_skip in log: $(grep -m1 -o 'img_skip[^,]*' $OUT/$v/fastlivo.log)"
done
