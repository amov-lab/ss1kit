# SS1 设备说明（FAST-LIVO2 部署后）

登录：`ssh amov@192.168.166.10`（密码 amov）。电脑用网线直连，电脑有线网卡设固定 IP，如 192.168.166.50/24。

## 目录：哪些能动，哪些不能动

| 路径 | 是什么 | 能否删除 |
|---|---|---|
| `~/spacesense_ros_driver/` | SS1 驱动（ToF 点云、IMU、RGB），`ss_camera.service` 运行它 | 不能 |
| `~/device/` | **相机标定文件**（按模组序列号），刷机会被覆盖，先备份 | 不能 |
| `~/.venvs/spirecv/` | 驱动、网页可视化终端用的 Python 环境 | 不能 |
| `~/spirecv-pro/`、`~/.sms/` | 厂商 SpireMS 中间件、网页可视化终端、RTSP 推流 | 不能 |
| `~/dmsdk/`、`~/amov_recorder/`、`~/spacesense_scripts/`、`~/scripts/`、`~/temp/` | 厂商 SDK、录制工具、脚本、服务文件和升级包 | 不能 |
| `~/amov_image_save/`（约 9 G） | 厂商系统镜像刷机包 | 要空间时先拷走再删 |
| `~/cl_cache/`、`~/.ros/log/` | GPU 缓存、ROS 日志（自动生成） | 可以 |
| `~/livo_ws/` | FAST-LIVO2 工作区：`src`、`install`、`build`、`deps/Sophus`、启动/停止脚本 | 不能（`runs/` 可清理） |
| `~/livo_ws/runs/` | 运行日志 `onboard.log`；网页启动的每次运行归档在 `web_<时间>/`（地图、轨迹、日志） | 拷走后可删 |
| `~/livo_ws/src/fast_livo2/Log/` | 命令行启动时的地图（`pcd/`）、轨迹（`result/ss1.txt`），下次运行覆盖 | 可以 |
| `~/bags/` | 录包（每分钟约 1.6 GB） | 拷到电脑并核对后可删 |
| `~/ss1web/` | 网页控制台（若已安装） | 不能 |
| `~/ss1_record_bag.py` | 录包程序（网页、电脑脚本、教程都引用此路径，不要移动） | 不能 |
| `~/ss1_live_relay.py`、`~/start_relay.sh` | “FAST-LIVO2 跑在电脑上”模式的数据转发 | 不能 |
| `~/s1_build.sh` | 在 S1 上编译 FAST-LIVO2 | 不能 |

## 服务

| 服务 / 文件 | 作用 |
|---|---|
| `ss_camera.service` | SS1 驱动（厂商） |
| `/etc/systemd/system/ss_camera.service.d/wait-net.conf` | 驱动开机时最多等 60 s 网线连通再启动（否则 DDS 主机 ID 不一致，点云卡顿） |
| `ss1web.service`（若已安装） | 开机启动网页控制台 http://192.168.166.10:8000/ |
| `ss1-dds-guard.service`（若已安装） | 网线晚插时自动重启驱动修复 DDS；日志 `journalctl -u ss1-dds-guard` |
| `/etc/sudoers.d/ss1web`（若已安装） | 网页“重启驱动”按钮的权限（仅这一条命令） |
| `smscore`、`smsvt`、`ros2-calib-to-sms` | 厂商中间件、网页可视化终端、标定转发 |

## 常用命令

```bash
systemctl is-active ss_camera                 # 驱动是否运行
/usr/local/lib/ss1/ss1_hostid_check.sh        # DDS 主机 ID（ok / mismatch），若已安装
sudo systemctl restart ss_camera              # mismatch 时重启驱动
cd ~/livo_ws && setsid nohup ./start_fastlivo_save.sh > /dev/null 2>&1 < /dev/null &   # 启动（停止时保存地图）
tail -f ~/livo_ws/runs/onboard.log | grep -E "diag|not synced"                         # 运行状态
~/livo_ws/stop_fastlivo.sh                    # 停止
df -h ~                                       # 剩余空间
```

命令行启动的用命令行停止，网页启动的在网页上停止，不要混用。完整说明见“SS1 FAST-LIVO2 命令行启动教程”。
