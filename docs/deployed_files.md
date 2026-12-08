# SS1 部署 FAST-LIVO2 与网页控制台后新增的文件

核对设备：相机模组 FK6BE0777334（fx 800.799），驱动 47b1f82，2026-12-08。用 `deploy/ss1_deploy.py install` + `web/ss1/install_s1.sh` + `web/ss1/install_system_s1.sh` 部署。

**厂商原有文件一个都没有修改。** 驱动的网络等待补丁是 systemd 的 drop-in 文件，不改 `ss_camera.service` 本身。

## 1. 用户目录 `/home/amov`（共约 83 MB）

| 路径 | 大小 | 用途 |
|---|---|---|
| `~/livo_ws/` | 36 MB | FAST-LIVO2 工作区（CMake 写死了这个路径，不能移动） |
| `~/livo_ws/src/`、`~/livo_ws/deps/` | 3.7 MB | 源码：FAST-LIVO2、vikit、Livox 消息定义、Sophus |
| `~/livo_ws/build/`、`~/livo_ws/log/` | 27.5 MB | 编译中间文件与编译日志（增量编译用，建议保留） |
| `~/livo_ws/install/` | 5.1 MB | 编译好的程序和配置（配置里是本机标定） |
| `~/livo_ws/runs/` | — | 运行日志、网页每次运行的归档 `web_<时间>/` |
| `~/livo_ws/env.sh` | — | 环境（ROS 2 + 工作区） |
| `~/livo_ws/start_fastlivo.sh` | — | 命令行启动（不保存地图） |
| `~/livo_ws/start_fastlivo_save.sh` | — | 命令行启动（停止时保存地图） |
| `~/livo_ws/start_fastlivo_pcsame.sh` | — | 命令行启动，每帧图像都处理 |
| `~/livo_ws/stop_fastlivo.sh` | — | 命令行停止 |
| `~/livo_ws/calib_sync.sh` | — | 每次启动前从驱动读本机标定，不一致才改写配置（一个镜像适配所有设备） |
| `~/ss1web/` | 47 MB | 网页控制台 http://192.168.166.10:8000/ |
| `~/ss1web/backend/` | 9.3 MB | 后端、网页文件、地图累积程序 |
| `~/ss1web/pylib/` | 38 MB | 离线安装的 Python 依赖（fastapi、uvicorn 等） |
| `~/ss1web/run_ss1web.sh` | — | 启动网页后端（小核 0–3，只监听有线网口） |
| `~/bags/` | — | 录包存放目录 |
| `~/ss1_record_bag.py` | 12 KB | 录包程序（网页、电脑脚本、教程都引用这个路径） |
| `~/ss1_calib_gen.py` | 12 KB | 从驱动读本机标定写入配置（`calib_sync.sh` 调用） |
| `~/s1_build.sh` | 4 KB | 在 S1 上编译 FAST-LIVO2 |
| `~/ss1_live_relay.py`、`~/start_relay.sh` | 16 KB | “FAST-LIVO2 跑在电脑上”模式的数据转发 |
| `~/README_SS1.md` | 4 KB | 设备上的文件和服务说明 |
| `~/.cmake/` | 很小 | 编译时 CMake 自动生成的包注册目录 |

## 2. 系统目录（root 所有，安装时需要 sudo）

| 路径 | 权限 | 用途 |
|---|---|---|
| `/etc/systemd/system/ss_camera.service.d/wait-net.conf` | 644 | 驱动开机时等网线接通再启动（避免 DDS 主机 ID 不一致导致点云卡顿） |
| `/etc/systemd/system/ss1web.service` | 644 | 开机启动网页控制台 |
| `/etc/systemd/system/multi-user.target.wants/ss1web.service` | 链接 | 上面服务的开机自启 |
| `/etc/systemd/system/ss1-dds-guard.service` | 644 | 网线晚插时自动重启驱动 |
| `/etc/systemd/system/multi-user.target.wants/ss1-dds-guard.service` | 链接 | 上面服务的开机自启 |
| `/usr/local/sbin/ss1_dds_guard.sh` | 755 | 自动修复服务运行的脚本 |
| `/usr/local/lib/ss1/ss1_hostid_check.sh` | 755 | 检查 DDS 主机 ID（网页和自动修复服务共用） |
| `/etc/sudoers.d/ss1web` | 440 | 只允许 amov 免密执行 `systemctl restart ss_camera.service`（网页“重启驱动”按钮） |

## 3. 运行时生成的文件（做镜像前应清理）

| 路径 | 说明 |
|---|---|
| `~/livo_ws/runs/*`（含 `web_state.json`） | 运行日志、网页运行归档 |
| `~/livo_ws/src/fast_livo2/Log/` 下的 `pcd/`、`result/` 内容 | 命令行运行的地图、轨迹 |
| `~/livo_ws/**/config/*.yaml.bak_*` | 标定改写时的配置备份 |
| `~/.ros/log/*` | ROS 日志 |
| `~/ss1web/ss1web.log` | 网页后端日志 |
| `~/bags/*` | 录包 |
| `~/.bash_history` | 命令历史 |
| `/dev/shm/ss1_map_full.bin` | 网页地图快照（内存文件系统，重启消失，不进镜像） |

清理命令（在 S1 上，FAST-LIVO2 和录包都停止后）：

```bash
rm -rf ~/livo_ws/runs/* ~/.ros/log/* ~/bags/*
find ~/livo_ws -name '*.yaml.bak_*' -delete
: > ~/ss1web/ss1web.log
rm -f ~/.bash_history
```

## 4. 全部撤销

```bash
# 系统部分
sudo systemctl disable --now ss1web ss1-dds-guard
sudo rm /etc/systemd/system/{ss1web,ss1-dds-guard}.service /etc/sudoers.d/ss1web /usr/local/sbin/ss1_dds_guard.sh
sudo rm -r /usr/local/lib/ss1 /etc/systemd/system/ss_camera.service.d/wait-net.conf
sudo systemctl daemon-reload
# 用户目录
rm -rf ~/livo_ws ~/ss1web ~/bags ~/.cmake
rm -f ~/ss1_record_bag.py ~/ss1_calib_gen.py ~/s1_build.sh ~/ss1_live_relay.py ~/start_relay.sh ~/README_SS1.md
```

`~/bags`、`~/livo_ws/runs` 里如有数据，先拷到电脑再删。
