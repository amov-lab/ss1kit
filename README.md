# SS1 实验包（ss1_kit）

SpaceSense S1（RK3588 + MRDVS S10 Ultra ToF + 鱼眼 RGB + IMU，ROS 2 Humble）上运行 FAST-LIVO2 的全部配套：
S1 上的启动脚本和录包、浏览器控制台、一键部署、电脑端回放和分析工具。算法本身在单独的仓库，作为子模块放在 `fastlivo2/`。

```bash
git clone --recursive <ss1_kit 地址>          # 已经 clone 过：git submodule update --init
```

## 目录

| 目录 | 内容 | 用在哪里 |
|---|---|---|
| `fastlivo2/` | **子模块**：FAST-LIVO2（ROS 2，SS1 + Odin1 支持）。S1 板载和电脑共用这一份源码 | S1、电脑 |
| `s1/` | 装到 S1 上的脚本：`start_fastlivo*.sh` / `stop_fastlivo.sh` / `env.sh`（→ `~/livo_ws/`），`ss1_record_bag.py`（录包）、`s1_build.sh`（编译）、`ss1_live_relay.py` + `start_relay.sh`（FAST-LIVO2 跑在电脑上时的数据转发）、`README_SS1.md`（设备上的文件说明）（→ `~/`） | S1 |
| `web/` | 浏览器控制台：启动/停止、彩色累积地图、轨迹、相机、录包、地图下载；开机自启和 DDS 自动修复的系统服务。见 [web/README.md](web/README.md) | S1（在电脑上构建） |
| `deploy/` | 一键部署：`make_bundle.sh` 打包、`ss1_deploy.py check / install / test`、`ss1_calib_gen.py`（按设备写标定）、`wait-net.conf`（驱动等网络就绪） | 电脑 |
| `pc/` | 电脑端：`env.sh` + `fastdds_ss1.xml`（发现 S1）、离线回放 `pc_offline.sh` + `bag_calib.py`、从电脑控制 S1 录包、Odin1 工具、录包查看、网页本机测试 | 电脑 |
| `analysis/` | 录包检查、闭合误差、地图质量、多台设备对比、SS1/Odin1 对比、3DGS 源数据对比、时间偏移、退化分析 | 电脑 |
| `docs/` | [命令行运行](docs/cmdline.md)、[部署后新增的文件](docs/deployed_files.md) | — |

## 常用流程

**部署到一台新 SS1**（电脑网线直连，S1 = 192.168.166.10，amov/amov）：
```bash
deploy/make_bundle.sh                    # fastlivo2/ + s1/ -> deploy/ss1_bundle.tgz（只含源码）
python3 deploy/ss1_deploy.py check       # 只读检查：系统、驱动、依赖、话题频率、DDS 主机 ID、本机标定
python3 deploy/ss1_deploy.py install     # 备份旧 ~/livo_ws -> 解压 -> S1 上编译（约 10 分钟）-> 写本机标定 -> wait-net
python3 deploy/ss1_deploy.py test        # 静止试运行 25 s
# 网页控制台（可选）
cd web && export PATH=$HOME/opt/node/bin:$PATH && (cd frontend && npm ci && npm run build)
ss1/install_s1.sh && ss1/install_system_s1.sh     # 第二步需要 S1 的 sudo
```

**更新**：改了 `s1/` 或 FAST-LIVO2 → 重新 `make_bundle.sh` + `ss1_deploy.py install`；只改网页 → `web/ss1/update_s1.sh`。

**电脑上**（`~/livo_ws` 放 `fastlivo2/` 的源码并编译，见 fastlivo2/README.md；`cp pc/env.sh pc/fastdds_ss1.xml ~/livo_ws/`）：
```bash
pc/pc_offline.sh <录包名> 2 offline                     # 离线回放，自动用录包设备的标定
pc/ss1_record_start.sh <名字> 600 1 1 1; pc/ss1_record_stop.sh   # 从电脑控制 S1 录全量包，录完自动下载
python3 analysis/ss1_repro_eval.py <录包名> live offline
```
录包默认在 `~/livo_ws/bags/<名字>/`，结果在 `~/livo_ws/runs/<名字>/`。

## 版本对应

`fastlivo2/` 子模块固定在某个提交上。改算法：在 FAST-LIVO2 仓库提交 → 这里 `cd fastlivo2 && git pull` → 回到本仓库 `git add fastlivo2 && git commit`。
S1 上装的版本：`deploy/make_bundle.sh` 打印打包时的 fastlivo2 提交号。

## S1 上的布局（部署后）

见 [s1/README_SS1.md](s1/README_SS1.md)（部署时也会放到 S1 的 `~/README_SS1.md`）。路径固定：`~/livo_ws`（CMake 写死）、`~/ss1_record_bag.py`、`~/ss1web/`。

## 设备地址和账号

电脑端脚本默认连接 SS1 出厂设置：`192.168.166.10`，账号 `amov` / `amov`。设备改过地址或密码时，用环境变量覆盖：

```bash
export SS1_HOST=192.168.166.10 SS1_USER=amov SS1_PASS=<密码>
```

`deploy/`、`web/ss1/`、`pc/*record*` 都读取这三个变量（安装系统服务时 `SS1_PASS` 也用作 sudo 密码）。
`pc/fastdds_ss1.xml` 里写的电脑有线网卡地址 192.168.166.124，换电脑时改成本机地址。

## 已知限制
- 户外点数多的大场景 S1 算力跟不上（同一份数据电脑离线正常）；长走廊会沿走廊漂移；没有回环。
- 点云很密的近距离场景，S1 上单帧处理约 80–90 ms，接近 100 ms 的帧间隔，会持续落后约 1 s（页面上“雷达/IMU 不同步”计数增长）。
- FAST-LIVO2 会保留视觉地图引用的历史图像，连续运行内存每分钟增长约 0.2–0.5 GB（16 GB 设备约 25–75 分钟耗尽），长时间运行注意。

## 许可证

本仓库为 MIT（见 [LICENSE](LICENSE)），以下部分除外：`web/` 基于 RVIZ-RQT-VISUAL，保留其 BSD-3-Clause（`web/LICENSE.RVIZ-RQT-VISUAL`）；`fastlivo2/` 子模块为 GPL-2.0。
