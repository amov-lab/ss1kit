# SS1 FAST-LIVO2 网页控制台

基于开源项目 [lovelyyoshino/RVIZ-RQT-VISUAL](https://github.com/lovelyyoshino/RVIZ-RQT-VISUAL)（BSD-3，见 `LICENSE.RVIZ-RQT-VISUAL`）修改，
这里只保留 SS1 控制台用到的代码；原项目的通用 RViz/RQT 页面已去掉。完整的修改历史在电脑上的
`~/SpaceSense1/web/RVIZ-RQT-VISUAL`（`ss1` 分支）。所有命令都在本目录（`ss1_kit/web`）下执行。

浏览器打开 `http://192.168.166.10:8000/`（电脑用网线直连 SS1）：

- 启动 / 停止 FAST-LIVO2：可选停止时保存地图、图像隔帧（10 Hz）/ 每帧（20 Hz）、同时录全量数据包（及最长时长）。
  启动前会检查 DDS 主机 ID；不一致时提示，可点“重启驱动”（需要 sudoers 规则，见下）或“仍然启动”。
- 3D 视图：彩色累积地图（5 cm 体素，最多 300 万点）、轨迹、当前位姿；可跟随、切换高度着色、调点大小。
  刷新页面会先下载全量地图再接增量；重新启动 FAST-LIVO2 时自动清空。
- 运行状态：运行时间、不同步警告、丢图、雷达/视觉地图规模、CPU 负载 / 温度、内存 / 磁盘、驱动状态。
- 相机：FAST-LIVO2 上色用的图像（≤5 Hz）。
- 录包：开始 / 停止，数据包在 S1 的 `~/bags/web_<时间>/`。
- 已保存的地图：每次停止后归档到 `~/livo_ws/runs/web_<时间>/`，可直接下载 PCD / 轨迹 / 日志。

## 组成
| 位置 | 作用 |
|---|---|
| `frontend/src/components/ss1/FastLivoView.vue` | 网页（默认首页） |
| `backend/app/api/v1/fastlivo.py` | 启停、状态、录包、地图下载 API |
| `backend/app/services/rosbridge.py` | 点云 / 图像转换、限频、按订阅发送（相对原项目的修改见提交说明） |
| `backend/ss1/ss1_map_accum.py` | S1 上把 `/cloud_registered` 累积成体素地图，发布增量 `/map_delta`，写全量 `/dev/shm/ss1_map_full.bin` |
| `ss1/run_ss1web.sh` | 在 S1 上启动（小核 0–3，只监听有线网口） |
| `ss1/install_s1.sh` / `ss1/update_s1.sh` | 从电脑离线安装 / 更新到 S1 |

## 安装 / 更新（在电脑上）
```bash
export PATH=$HOME/opt/node/bin:$PATH
cd frontend && npm ci && npm run build && cd ..   # npm ci 需要联网（或拷一份 node_modules）
ss1/install_s1.sh            # 首次：离线安装 Python 依赖到 S1 的 ~/ss1web/pylib，并启动
ss1/update_s1.sh             # 之后：只更新代码和网页，重启
```
`ss1/wheels-aarch64/` 是 S1（Python 3.10, aarch64）用的依赖包，由
`pip download --only-binary=:all: --platform manylinux2014_aarch64 --python-version 310 -d ss1/wheels-aarch64 fastapi==0.104.1 "uvicorn[standard]==0.24.0" websockets==12.0 pydantic-settings==2.5.0 psutil==6.1.1` 生成。

## 开机自启、自动修复驱动、网页重启驱动（需要 sudo，一次性：`ss1/install_system_s1.sh`）
| 组件 | 作用 |
|---|---|
| `ss1web.service` | 开机自动启动网页控制台（`KillMode=process`：重启网页服务不会打断正在运行的 FAST-LIVO2） |
| `ss1-dds-guard.service`（`ss1_dds_guard.sh` + `ss1_hostid_check.sh`） | 有线网口每次接通（及开机时）检查 DDS 主机 ID，不一致就自动重启驱动；FAST-LIVO2 运行中不重启。日志：`journalctl -u ss1-dds-guard` |
| `/etc/sudoers.d/ss1web` | 只允许 amov 免密执行 `systemctl restart ss_camera.service`，网页上的“重启驱动”按钮用它 |

脚本放在 root 所有的 `/usr/local/sbin`、`/usr/local/lib/ss1`（不放在用户目录，避免普通用户改了以 root 运行）。卸载命令见脚本开头注释。

## 资源占用（1 号机实测）
网页后端约 26% 单个小核，地图累积约 20% 单个小核；FAST-LIVO2 在大核 4–7。网页开着运行时不同步警告 0、录包 IMU 200 Hz。

## 电脑上测试（不需要 S1）
`../pc/web_pc_test.sh [录包]`：用录包里的 FAST-LIVO2 输出回放，后端跑在 http://127.0.0.1:8765/ 。
需要一个装了依赖的 Python 虚拟环境（默认 `~/SpaceSense1/web/venv-pc`，可用 `SS1WEB_VENV=` 指定）：
`python3 -m venv --system-site-packages venv-pc && venv-pc/bin/pip install fastapi==0.104.1 "uvicorn[standard]==0.24.0" websockets==12.0 pydantic-settings==2.5.0 psutil`
