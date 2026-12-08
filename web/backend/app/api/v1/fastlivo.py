"""[ss1] FAST-LIVO2 control for the SS1 (runs on the S1 next to the SS1 driver).

POST /api/v1/fastlivo/start   {save_map, img_skip, record, record_max_s, force}
POST /api/v1/fastlivo/stop    (async: FAST-LIVO2 SIGINT -> map saved -> relay/accum stop -> recording stop -> archive)
GET  /api/v1/fastlivo/status
POST /api/v1/fastlivo/record/start {max_s} | /record/stop     (raw-only recording when FAST-LIVO2 is not running)
GET  /api/v1/fastlivo/map_full                     full accumulated map (binary, see ss1_map_accum.py)
GET  /api/v1/fastlivo/maps | /maps/{run}/{file}    saved maps / trajectories of earlier runs (download)
POST /api/v1/fastlivo/driver/restart               sudo -n systemctl restart ss_camera (needs a sudoers rule)
Paths come from environment variables (defaults = the SS1 layout).
"""
import os, re, json, time, glob, shutil, signal, struct, threading, subprocess
from pathlib import Path
from typing import Optional
from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel

router = APIRouter()
H = Path.home()
WS = Path(os.environ.get('SS1_LIVO_WS', H / 'livo_ws'))
BAGS = Path(os.environ.get('SS1_BAGS', H / 'bags'))
RECORDER = Path(os.environ.get('SS1_RECORDER', H / 'ss1_record_bag.py'))
VENV_PY = os.environ.get('SS1_VENV_PY', str(H / '.venvs/spirecv/bin/python'))
ACCUM = Path(os.environ.get('SS1_ACCUM', Path(__file__).resolve().parents[3] / 'ss1' / 'ss1_map_accum.py'))
SNAP = Path(os.environ.get('SS1_MAP_SNAP', '/dev/shm/ss1_map_full.bin'))
DRIVER_SETUP = Path(os.environ.get('SS1_DRIVER_SETUP', H / 'spacesense_ros_driver/install/setup.bash'))
RUNS = WS / 'runs'; LOGDIR = WS / 'src/fast_livo2/Log'; ONBOARD_LOG = RUNS / 'onboard.log'
STATE_FILE = RUNS / 'web_state.json'
ROS = f'source /opt/ros/humble/setup.bash; source {WS}/env.sh'

_lock = threading.Lock()
_state = {'phase': 'idle', 'run': None, 'opts': None, 'started': None, 'pgids': {}, 'record': None, 'message': '',
          'hostid': None, 'last_run': None}


def _save():
    try:
        RUNS.mkdir(parents=True, exist_ok=True); STATE_FILE.write_text(json.dumps(_state))
    except Exception:
        pass


def _load():
    try:
        _state.update(json.loads(STATE_FILE.read_text()))
    except Exception:
        pass


_load()


def _spawn(cmd: str, log: Path) -> int:
    log.parent.mkdir(parents=True, exist_ok=True)
    # the backend itself runs on the little cores (taskset 0-3): give children all cores back (FAST-LIVO2's launch pins
    # itself to 4-7, the accumulator to 0-3); a recorder confined to cores 0-3 drops IMU samples
    cmd = f'taskset -cp 0-{(os.cpu_count() or 8) - 1} $$ >/dev/null 2>&1; ' + cmd
    p = subprocess.Popen(['bash', '-c', cmd], stdout=open(log, 'ab'), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                         start_new_session=True, cwd=str(WS))
    return p.pid   # = process group id (new session)


def _alive(pgid: Optional[int]) -> bool:
    if not pgid:
        return False
    try:
        os.killpg(pgid, 0); return True
    except (ProcessLookupError, PermissionError):
        return False


def _signal(pgid: Optional[int], sig) -> None:
    if pgid:
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            pass


def _fastlivo_running() -> bool:
    return subprocess.run(['pgrep', '-f', 'lib/fast_livo/fastlivo_mapping'], capture_output=True).returncode == 0


def _hostid_check() -> dict:
    """Fast DDS host id of the SS1 driver vs. a process started now: a mismatch means the driver started before the network
    (UDP loopback instead of shared memory -> ~1 s point cloud holds). Takes ~6 s."""
    probe = ("import rclpy,time;from std_msgs.msg import Empty;rclpy.init();n=rclpy.create_node('ss1web_hostid_probe');"
             "p=n.create_publisher(Empty,'/ss1web_hostid_probe',1);t=time.time()\nwhile time.time()-t<10: rclpy.spin_once(n,timeout_sec=0.1)")
    pr = subprocess.Popen(['bash', '-c', f'source /opt/ros/humble/setup.bash; exec python3 -c "{probe}"'],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    time.sleep(5)
    out = subprocess.run(['bash', '-c', f"source /opt/ros/humble/setup.bash; "
                          f"ros2 topic info -v /ss1/camera1/lidar/point_cloud | grep -A6 'Node name: ss_camera' | grep GID | cut -c6-17; "
                          f"echo ---; ros2 topic info -v /ss1web_hostid_probe | grep GID | cut -c6-17"],
                         capture_output=True, text=True, timeout=30).stdout
    _signal(pr.pid, signal.SIGTERM)
    drv, new = (out.split('---') + [''])[:2]
    drv, new = drv.split(), new.split()
    ok = bool(drv) and bool(new) and drv[0] == new[0]
    return {'ok': ok, 'driver': drv[0] if drv else None, 'new_process': new[0] if new else None, 'checked': time.time(),
            'hint': '' if ok else ('SS1 驱动未运行或没有点云' if not drv else '驱动在网络就绪前启动：点云会卡顿约 1 s，请重启驱动')}


class StartOpts(BaseModel):
    save_map: bool = True
    img_skip: int = 2
    record: bool = False
    record_max_s: int = 900
    force: bool = False


class RecordOpts(BaseModel):
    max_s: int = 900


def _start_record(max_s: int, algo: bool) -> dict:
    name = time.strftime('web_%m%d_%H%M%S')
    BAGS.mkdir(parents=True, exist_ok=True)
    (BAGS / f'{name}.stop').unlink(missing_ok=True)
    cmd = (f'source /opt/ros/humble/setup.bash; source {DRIVER_SETUP}; '
           f'exec nice -n 10 {VENV_PY} -u {RECORDER} {int(max_s)} {BAGS / name} 90 1 {1 if algo else 0} 1')
    pg = _spawn(cmd, BAGS / f'{name}.log')
    return {'name': name, 'pgid': pg, 'started': time.time(), 'max_s': int(max_s), 'algo': algo}


def _stop_record(rec: dict, wait_s: int = 150) -> str:
    if not rec:
        return ''
    (BAGS / f"{rec['name']}.stop").touch()
    log = BAGS / f"{rec['name']}.log"
    for _ in range(wait_s):
        if not _alive(rec['pgid']) or (log.exists() and 'done ' in log.read_text(errors='replace')):
            break
        time.sleep(1)
    tail = log.read_text(errors='replace').strip().splitlines()[-1:] if log.exists() else []
    return tail[0][:300] if tail else ''


@router.post('/fastlivo/start')
def start(opts: StartOpts):
    with _lock:
        if _state['phase'] in ('running', 'starting', 'stopping') or _fastlivo_running():
            raise HTTPException(409, f"FAST-LIVO2 已在运行（{_state['phase']}）")
        hid = _hostid_check(); _state['hostid'] = hid
        if not hid['ok'] and not opts.force:
            raise HTTPException(412, f"DDS 主机 ID 检查未通过：{hid['hint']}（driver {hid['driver']} / new {hid['new_process']}）")
        _state.update(phase='starting', opts=opts.dict(), started=time.time(), pgids={}, message='', record=None,
                      run=time.strftime('web_%m%d_%H%M%S'))
        for f in [LOGDIR / 'result/ss1.txt', *LOGDIR.glob('pcd/all_*_points.pcd')]:
            Path(f).unlink(missing_ok=True)
        ONBOARD_LOG.write_text('')
        pg = _state['pgids']
        pg['fastlivo'] = _spawn(f"{ROS}; {WS}/calib_sync.sh; exec ros2 launch fast_livo mapping_ss1_onboard.launch.py "
                                f"save_map:={'true' if opts.save_map else 'false'} img_skip:={int(opts.img_skip)}", ONBOARD_LOG)
        relay = WS / 'install/fast_livo/share/fast_livo/scripts/ss1_viz_relay.py'
        pg['relay'] = _spawn(f'{ROS}; exec {VENV_PY} -u {relay} 10 80', RUNS / 'viz_relay.log')
        pg['accum'] = _spawn(f'{ROS}; exec taskset -c 0-3 nice -n 10 python3 -u {ACCUM} 0.05 1.0 3000000 {SNAP} 2.0',
                             RUNS / 'map_accum.log')
        if opts.record:
            _state['record'] = _start_record(opts.record_max_s, algo=True)
        _state['phase'] = 'running'; _save()
        return {'ok': True, 'run': _state['run'], 'hostid': hid}


def _stop_worker():
    msgs = []
    try:
        pg = _state['pgids']; opts = _state.get('opts') or {}
        _signal(pg.get('fastlivo'), signal.SIGINT)
        if opts.get('save_map'):
            for _ in range(180):
                txt = ONBOARD_LOG.read_text(errors='replace') if ONBOARD_LOG.exists() else ''
                if 'Downsampled point cloud data saved' in txt or not _alive(pg.get('fastlivo')):
                    break
                time.sleep(1)
        for _ in range(30):
            if not _alive(pg.get('fastlivo')):
                break
            time.sleep(1)
        _signal(pg.get('fastlivo'), signal.SIGKILL)
        for k in ('relay', 'accum'):
            _signal(pg.get(k), signal.SIGINT)
        time.sleep(2)
        for k in ('relay', 'accum'):
            _signal(pg.get(k), signal.SIGKILL)
        if _state.get('record'):
            msgs.append('录包：' + _stop_record(_state['record']))
        # archive this run's outputs for download
        out = RUNS / (_state.get('run') or time.strftime('web_%m%d_%H%M%S')); out.mkdir(parents=True, exist_ok=True)
        for src in [LOGDIR / 'result/ss1.txt', LOGDIR / 'pcd/all_downsampled_points.pcd', LOGDIR / 'pcd/all_raw_points.pcd']:
            if src.exists():
                shutil.move(str(src), str(out / ('traj.txt' if src.name == 'ss1.txt' else src.name)))
        if ONBOARD_LOG.exists():
            shutil.copy(ONBOARD_LOG, out / 'fastlivo.log')
        txt = (out / 'fastlivo.log').read_text(errors='replace') if (out / 'fastlivo.log').exists() else ''
        msgs.append(f"地图已保存到 {out.name}" if (out / 'all_downsampled_points.pcd').exists() else '未保存地图')
        if 'process has died' in txt:
            msgs.append('FAST-LIVO2 退出时崩溃（地图已在崩溃前保存）' if 'data saved' in txt else 'FAST-LIVO2 异常退出')
        _state['last_run'] = out.name
    except Exception as e:
        msgs.append(f'停止出错：{e}')
    finally:
        _state.update(phase='idle', pgids={}, record=None, message='；'.join(m for m in msgs if m)); _save()


@router.post('/fastlivo/stop')
def stop():
    with _lock:
        if _state['phase'] not in ('running', 'starting'):
            if _fastlivo_running():
                raise HTTPException(409, 'FAST-LIVO2 不是由网页启动的，请用 ~/livo_ws/stop_fastlivo.sh 停止')
            return {'ok': True, 'phase': _state['phase']}
        _state['phase'] = 'stopping'; _save()
    threading.Thread(target=_stop_worker, daemon=True).start()
    return {'ok': True, 'phase': 'stopping'}


@router.post('/fastlivo/record/start')
def record_start(opts: RecordOpts):
    with _lock:
        if _state.get('record') and _alive(_state['record']['pgid']):
            raise HTTPException(409, '已经在录包')
        _state['record'] = _start_record(opts.max_s, algo=_state['phase'] == 'running'); _save()
        return {'ok': True, 'record': _state['record']}


@router.post('/fastlivo/record/stop')
def record_stop():
    rec = _state.get('record')
    if not rec:
        return {'ok': True, 'message': '没有在录包'}
    msg = _stop_record(rec); _state['record'] = None; _save()
    return {'ok': True, 'message': msg}


def _sys() -> dict:
    d = {}
    try:
        la = os.getloadavg(); d['load'] = [round(x, 2) for x in la]
        temps = [int(Path(p).read_text()) / 1000 for p in glob.glob('/sys/class/thermal/thermal_zone*/temp')]
        d['temp_c'] = max(temps) if temps else None
        mi = dict(re.findall(r'(\w+):\s+(\d+)', Path('/proc/meminfo').read_text()))
        d['mem_used_pct'] = round(100 * (1 - int(mi['MemAvailable']) / int(mi['MemTotal'])), 1)
        du = shutil.disk_usage(str(H)); d['disk_free_gb'] = round(du.free / 1e9, 1)
        d['driver'] = subprocess.run(['systemctl', 'is-active', 'ss_camera.service'], capture_output=True, text=True).stdout.strip()
        try:
            import psutil; d['cpu_pct'] = psutil.cpu_percent(interval=None); d['cpu_per_core'] = psutil.cpu_percent(interval=None, percpu=True)
        except Exception:
            pass
    except Exception as e:
        d['error'] = str(e)
    return d


@router.get('/fastlivo/status')
def status():
    s = dict(_state)
    if s['phase'] == 'running' and not _alive(s['pgids'].get('fastlivo')):
        s['phase'] = 'crashed'
    txt = ONBOARD_LOG.read_text(errors='replace')[-400000:] if ONBOARD_LOG.exists() else ''
    diag = re.findall(r'\[diag\]([^\n]*)', txt)
    s['diag'] = diag[-1].strip()[:240] if diag else ''
    s['not_synced'] = txt.count('not synced')
    m = re.findall(r'dropped (\d+) old images', txt); s['img_dropped'] = int(m[-1]) if m else 0
    rec = s.get('record')
    if rec:
        log = BAGS / f"{rec['name']}.log"
        last = log.read_text(errors='replace').strip().splitlines()[-1] if log.exists() and log.stat().st_size else ''
        rec = dict(rec, alive=_alive(rec['pgid']), progress=last[:300],
                   size_gb=round(sum(f.stat().st_size for f in (BAGS / rec['name']).glob('*')) / 1e9, 2) if (BAGS / rec['name']).exists() else 0)
        s['record'] = rec
    try:
        with open(SNAP, 'rb') as f:
            hdr = f.read(24)
        if hdr[:8] == b'SS1MAP1\0':
            s['map_session'], s['map_points'] = struct.unpack_from('<qq', hdr, 8)
    except Exception:
        pass
    s['system'] = _sys()
    s['now'] = time.time()   # S1 clock (may differ from the browser's): for the run time
    return s


@router.get('/fastlivo/map_full')
def map_full():
    if not SNAP.exists():
        raise HTTPException(404, '还没有地图')
    return FileResponse(str(SNAP), media_type='application/octet-stream', headers={'Cache-Control': 'no-store'})


@router.get('/fastlivo/hostid')
def hostid():
    _state['hostid'] = _hostid_check(); return _state['hostid']


@router.post('/fastlivo/driver/restart')
def driver_restart():
    r = subprocess.run(['sudo', '-n', 'systemctl', 'restart', 'ss_camera.service'], capture_output=True, text=True)
    if r.returncode != 0:
        raise HTTPException(500, '无法重启驱动（需要 sudoers 规则）：' + (r.stderr.strip() or r.stdout.strip()))
    time.sleep(15)
    return {'ok': True, 'hostid': hostid()}


SAFE = re.compile(r'^[A-Za-z0-9_.-]+$')


@router.get('/fastlivo/maps')
def maps():
    out = []
    for d in sorted((d for d in RUNS.iterdir() if d.is_dir()), key=lambda p: p.stat().st_mtime, reverse=True):
        files = [{'name': f.name, 'mb': round(f.stat().st_size / 1e6, 1)} for f in sorted(d.iterdir())
                 if f.is_file() and f.suffix in ('.pcd', '.txt', '.log')]
        if any(f['name'].endswith('.pcd') for f in files):
            out.append({'run': d.name, 'time': d.stat().st_mtime, 'files': files})
    return out[:50]


@router.get('/fastlivo/maps/{run}/{name}')
def map_file(run: str, name: str):
    if not (SAFE.match(run) and SAFE.match(name)):
        raise HTTPException(400, 'bad name')
    p = RUNS / run / name
    if not p.is_file():
        raise HTTPException(404, 'not found')
    return FileResponse(str(p), filename=f'{run}_{name}')
