# SS1 上用命令行运行 FAST-LIVO2

在线版（随时更新）：“SS1 FAST-LIVO2 命令行启动教程”文档。这里是随代码保存的简版。
装了网页控制台的设备也可以直接用浏览器打开 http://192.168.166.10:8000/ 操作，但**命令行启动的用命令行停止，网页启动的在网页上停止，不要混用**。

## 前提
- 电脑用网线直连 SS1（192.168.166.10）；电脑有线网卡设固定 IP，如 192.168.166.50/24。账号 amov / amov。
- 先接好网线再给 SS1 上电。驱动比网线先起来，DDS 主机 ID 会不一致，点云每隔一阵卡顿约 1 s。

## 启动前检查
```bash
ssh amov@192.168.166.10
systemctl is-active ss_camera                 # active
/usr/local/lib/ss1/ss1_hostid_check.sh        # ok（装了网页控制台/自动修复的设备）
# 没装的设备：journalctl -u ss_camera -b | grep "starting anyway" 有输出 = 驱动在网络之前启动了
sudo systemctl restart ss_camera              # 不一致时重启驱动，约 20 s 后再启动 FAST-LIVO2
```

## 启动 / 查看 / 停止
```bash
cd ~/livo_ws
setsid nohup ./start_fastlivo_save.sh > /dev/null 2>&1 < /dev/null &   # 板载配置，停止时保存地图
#   ./start_fastlivo.sh        同上但不保存地图
#   ./start_fastlivo_pcsame.sh 每帧图像都处理（与电脑离线参数一致，S1 算力吃紧）
tail -f ~/livo_ws/runs/onboard.log | grep -E "diag|not synced"         # 每 5 s 一行 [diag]
~/livo_ws/stop_fastlivo.sh
```
结果（下次运行会覆盖，先拷走）：地图 `~/livo_ws/src/fast_livo2/Log/pcd/`，轨迹 `Log/result/ss1.txt`，日志 `~/livo_ws/runs/onboard.log`。

## 同时录全量数据包
```bash
source /opt/ros/humble/setup.bash; source ~/spacesense_ros_driver/install/setup.bash
N=all_$(date +%m%d_%H%M%S)
setsid nohup nice -n 10 ~/.venvs/spirecv/bin/python -u ~/ss1_record_bag.py 1080 ~/bags/$N 90 1 1 1 > ~/bags/$N.log 2>&1 < /dev/null &
touch ~/bags/$N.stop      # 停止（先停 FAST-LIVO2 再停录包）
```
参数：最长秒数、输出目录、JPEG 质量、每几帧录一张 RGB、是否录 FAST-LIVO2 输出、是否录驱动全部话题。约 1.6 GB/分钟。

## 电脑上用 rviz2 看（装了 ROS 2 的电脑）
```bash
source ~/livo_ws/env.sh          # = ss1_kit/pc/env.sh，加载 fastdds_ss1.xml 单播发现 S1
ros2 launch fast_livo rviz_ss1_remote.launch.py
```
看不到数据：没 source env.sh；`ROS_DOMAIN_ID` 两边不一致；`fastdds_ss1.xml` 里写的电脑 IP（192.168.166.124）要改成本机的。

## 注意
- 风扇不转的设备不要跑（过热降频 → 雷达掉帧 → 跟丢 → 地图失控增长直到内存耗尽）。
- 厂商的网页可视化终端和 RTSP 推流会占 20–65% CPU，在线建图时最好关掉。
- 跟丢后不会自动恢复：位姿乱飞或 `not synced` 刷屏时尽快停止。
