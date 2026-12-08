#!/usr/bin/env python3
"""Deploy the SS1 FAST-LIVO2 port (as running on the first S1) to another SS1 at the same IP.

  python3 ss1_deploy.py check     read-only: OS/ROS/driver/libraries/venv/topics/DDS host id/disk/existing install
  python3 ss1_deploy.py install   back up an existing ~/livo_ws, unpack ss1_bundle.tgz (source + prebuilt install +
                                  Sophus + start scripts + recorder), verify the binary's libraries (rebuild on the
                                  device if anything is missing), write THIS device's camera intrinsics and
                                  lidar->camera extrinsic into the config (ss1_calib_gen.py), install the
                                  ss_camera network-wait drop-in (sudo; the driver is NOT restarted)
  python3 ss1_deploy.py test      25 s stationary FAST-LIVO2 run: starts, gets data, no errors, static TF, then stops
Bundle made from the first S1 on 2026-12-01 (driver 26991e3); source updated for driver >= 7fa6798 (own TF tree,
float32 intensity), fast_livo is rebuilt on the device during install. Lidar->IMU extrinsic is kept (same module design).
"""
import sys, os, time, re, paramiko

# device address and login: defaults are the SS1 factory values; override with SS1_HOST / SS1_USER / SS1_PASS
HOST, USER, PW = (os.environ.get('SS1_HOST', '192.168.166.10'), os.environ.get('SS1_USER', 'amov'),
                  os.environ.get('SS1_PASS', 'amov'))
HERE = os.path.dirname(os.path.abspath(__file__))
MODE = sys.argv[1] if len(sys.argv) > 1 else 'check'
NS = '/ss1/camera1'
ROS = 'source /opt/ros/humble/setup.bash; source ~/spacesense_ros_driver/install/setup.bash 2>/dev/null;'

c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
try:
    c.connect(HOST, username=USER, password=PW, look_for_keys=False, allow_agent=False, timeout=10)
except Exception as e:
    sys.exit(f'cannot connect to {HOST}: {e}')


def run(cmd, t=300):
    _, o, e = c.exec_command(cmd, timeout=t)
    out = o.read().decode() + e.read().decode()
    return out.replace(f'[sudo] password for {USER}: ', '')


ok_all = [True]
TF_PROBE = r"""
# full TF tree check: camera_init -> aft_mapped -> ss_imu -> (driver camera_link ->) lidar -> camera, values vs config
import rclpy, time, re, os, numpy as np
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
def qmat(x, y, z, w):
    n_ = (x * x + y * y + z * z + w * w) ** 0.5; x, y, z, w = x / n_, y / n_, z / n_, w / n_
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
ang = lambda M: float(np.degrees(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1))))
cfg = open(os.path.expanduser('~/livo_ws/install/fast_livo/share/fast_livo/config/ss1.yaml')).read()
num = lambda key: [float(v) for v in re.search(r'^\s*' + key + r':\s*\[([^\]]*)\]', cfg, re.M).group(1).split(',')]
base = re.search(r'^\s*tf_driver_base:\s*"([^"]*)"', cfg, re.M); base = base.group(1) if base else ''
lid, cam = ('lidar', 'camera_color') if base else ('ss_tof', 'ss_rgb')
rclpy.init(); n = rclpy.create_node('ss1_tf_probe'); buf = Buffer(); TransformListener(buf, n)
t0 = time.time()
while time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
def get(a, b):
    try:
        tr = buf.lookup_transform(a, b, rclpy.time.Time(), Duration(seconds=1.0)).transform
        return qmat(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w), np.array([tr.translation.x, tr.translation.y, tr.translation.z])
    except Exception as e:
        return None, str(e)[:80]
Ril, til = get('ss_imu', lid)
if Ril is None: print(f'ss_imu->{lid} | {til} FAIL')
else:
    eR = ang(Ril.T @ np.array(num('extrinsic_R')).reshape(3, 3)); et = np.linalg.norm(til - num('extrinsic_T')) * 1000
    print(f'ss_imu->{lid} | vs extrinsic_R/T: {eR:.3f} deg, {et:.2f} mm ' + ('OK' if eR < 0.05 and et < 0.5 else 'FAIL'))
Rlc, tlc = get(lid, cam)
if Rlc is None: print(f'{lid}->{cam} | {tlc} FAIL')
else:
    Rcl = np.array(num('Rcl')).reshape(3, 3); Pcl = np.array(num('Pcl'))     # p_C = Rcl p_L + Pcl  <=> camera pose in lidar: Rcl^T, -Rcl^T Pcl
    eR = ang(Rlc.T @ Rcl.T); et = np.linalg.norm(tlc + Rcl.T @ Pcl) * 1000
    print(f'{lid}->{cam} | vs Rcl/Pcl: {eR:.3f} deg, {et:.2f} mm ' + ('OK' if eR < 0.05 and et < 0.5 else 'FAIL'))
Rw, tw = get('camera_init', cam)
print(f'camera_init->{cam} | ' + ('connected OK' if Rw is not None else f'{tw} FAIL'))
"""
RATE_PROBE = """
import rclpy, time, struct
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, Imu
rclpy.init(); n = rclpy.create_node('ss1_rate_probe'); st = {}
def mk(k):
    st[k] = []
    return lambda b: st[k].append(struct.unpack_from('<i', b, 4)[0] + struct.unpack_from('<I', b, 8)[0] * 1e-9)
for t, T in (('/ss1/camera1/lidar/point_cloud', PointCloud2), ('/ss1/camera1/imu', Imu), ('/ss1/camera1/color/image_raw', Image)):
    n.create_subscription(T, t, mk(t), QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE), raw=True)
t0 = time.time()
while time.time() - t0 < 10: rclpy.spin_once(n, timeout_sec=0.02)
for k, v in st.items():
    v = sorted(v); d = [b - a for a, b in zip(v, v[1:])]
    print(k, (len(v) - 1) / (v[-1] - v[0]) if len(v) > 2 else 0.0, max(d) * 1e3 if d else 0.0)
"""


def item(name, ok, detail='', fatal=False):
    flag = 'OK  ' if ok else ('FAIL' if fatal else 'WARN')
    if not ok and fatal: ok_all[0] = False
    print(f'  [{flag}] {name:28s} {detail}')


def check():
    print(f'== preflight on {HOST}')
    info = run("hostname; uname -m; . /etc/os-release; echo $PRETTY_NAME; uname -r; date '+%F %T %Z'; nproc; free -g | awk '/Mem/{print $2}'; df -BG --output=avail / | tail -1").split('\n')
    host, arch, osn, kern, dt, ncpu, mem, free = (info + [''] * 8)[:8]
    item('hostname / clock', True, f'{host}  ({dt})')
    item('arch', arch == 'aarch64', arch, fatal=True)
    item('OS', '22.04' in osn, f'{osn}, kernel {kern}', fatal=True)
    item('CPU / RAM', int(ncpu or 0) >= 8, f'{ncpu} cores, {mem} GB')
    fg = int(re.sub(r'\D', '', free) or 0)
    item('disk free', fg >= 10, f'{fg} GB (full recording ~1.6 GB/min)')
    item('ROS 2 Humble', run('test -f /opt/ros/humble/setup.bash && echo y').strip() == 'y', '/opt/ros/humble', fatal=True)
    dv = run('cd ~/spacesense_ros_driver 2>/dev/null && git log -1 --format="%h %ci %s" 2>/dev/null || echo none').strip()
    old = open(os.path.join(HERE, 'old_driver_version.txt')).read().strip()
    item('SS1 driver version', dv.split(' ')[0] == old.split(' ')[0], f'{dv}   (first S1: {old})')
    st = run('systemctl is-active ss_camera.service').strip()
    item('ss_camera.service', st == 'active', st, fatal=True)
    libs = {'/usr/local/lib/libcv_bridge.so': 'cv_bridge (/usr/local)', '/usr/local/lib/libopencv_world.so.4.5': 'OpenCV 4.5 world (/usr/local)',
            '/lib/aarch64-linux-gnu/libpcl_common.so.1.12': 'PCL 1.12', '/lib/aarch64-linux-gnu/libboost_filesystem.so.1.74.0': 'Boost 1.74'}
    for p, nme in libs.items():
        item(nme, run(f'test -e {p} && echo y').strip() == 'y', p, fatal=False)
    pk = run("dpkg -l | awk '{print $2}' | grep -E '^(libpcl-dev|libeigen3-dev|ros-humble-pcl-conversions|ros-humble-image-transport|ros-humble-rosbag2-py|ros-humble-tf2-ros)$'").split()
    item('build packages (rebuild only)', len(pk) == 6, ', '.join(pk) or 'none')
    vv = run("~/.venvs/spirecv/bin/python -c 'import cv2,numpy;print(cv2.__version__,numpy.__version__)' 2>&1").strip()
    item('venv spirecv (cv2, numpy)', re.match(r'^\d', vv) is not None, vv[:60], fatal=True)
    ex = run('test -d ~/livo_ws && du -sh ~/livo_ws | cut -f1 || echo none').strip()
    item('existing ~/livo_ws', True, ex if ex == 'none' else f'{ex} (will be moved to ~/livo_ws.bak_<time>)')
    item('network-wait drop-in', run('test -f /etc/systemd/system/ss_camera.service.d/wait-net.conf && echo y').strip() == 'y', 'present' if run('test -f /etc/systemd/system/ss_camera.service.d/wait-net.conf && echo y').strip() == 'y' else 'not installed yet (install step adds it)')
    # topics and rates
    tl = run(f'{ROS} ros2 topic list 2>/dev/null')
    need = [f'{NS}/lidar/point_cloud', f'{NS}/imu', f'{NS}/color/image_raw', f'{NS}/color/camera_info', f'{NS}/extrinsics/lidar_to_color']
    for tpc in need:
        item(f'topic {tpc.split(NS)[-1]}', tpc in tl, '', fatal=True)
    # rates from header stamps with a raw (no-deserialize) subscriber: `ros2 topic hz` cannot keep up with 6 MB images
    c.open_sftp().putfo(__import__('io').BytesIO(RATE_PROBE.encode()), '/tmp/ss1_rate_probe.py')
    hz = run(f'{ROS} ~/.venvs/spirecv/bin/python /tmp/ss1_rate_probe.py 2>/dev/null; rm -f /tmp/ss1_rate_probe.py', 120)
    for line in hz.strip().split('\n'):
        if not line.strip(): continue
        tpc, r, mx = line.split(' '); r = float(r); mx = float(mx)
        nom = {'point_cloud': 10, 'imu': 200, 'image_raw': 20}[tpc.split('/')[-1]]
        item(f'rate {tpc.split(NS)[-1]}', abs(r - nom) < 0.1 * nom, f'{r:.1f} Hz (expected {nom}), max gap {mx:.0f} ms', fatal=True)
    # Fast DDS host id: the driver's GUID host bytes must equal those of a process started now (network up);
    # driver started before eth0 had carrier -> 7f.01 -> treated as remote -> UDP loopback overflow -> ~1 s holds
    c.exec_command("source /opt/ros/humble/setup.bash; nohup python3 -c \"import rclpy,time;from std_msgs.msg import Empty;rclpy.init();n=rclpy.create_node('hostid_probe');p=n.create_publisher(Empty,'/ss1_hostid_probe',1);t=time.time()\nwhile time.time()-t<12: rclpy.spin_once(n,timeout_sec=0.1)\" > /dev/null 2>&1 &")
    time.sleep(6)
    gd = run(f'{ROS} ros2 topic info -v {NS}/lidar/point_cloud | grep -A6 "Node name: ss_camera" | grep GID | cut -c6-17').split()
    gp = run(f'{ROS} ros2 topic info -v /ss1_hostid_probe | grep GID | cut -c6-17').split()
    same = bool(gd) and bool(gp) and gd[0] == gp[0]
    item('DDS host id driver = new proc', same, f'driver {gd[0] if gd else "?"} / new process {gp[0] if gp else "?"}' +
         ('' if same else '  -> driver started before the network: sudo systemctl restart ss_camera'), fatal=True)
    # calibration preview
    c.open_sftp().put(os.path.join(HERE, 'ss1_calib_gen.py'), '/tmp/ss1_calib_gen.py')
    cal = run('source /opt/ros/humble/setup.bash; python3 /tmp/ss1_calib_gen.py --dry-run 2>&1 | grep -E "camera_info|lidar_to_color|ERROR|WARN"; rm -f /tmp/ss1_calib_gen.py', 60)
    print('  calibration published by this device:\n    ' + cal.strip().replace('\n', '\n    '))
    ref = 'fx 802.678 fy 802.261 cx 800.658 cy 655.094'
    item('different device than first S1', ref not in cal, 'yes (own calibration)' if ref not in cal else 'SAME intrinsics as the first S1 - is this the old device?')
    print('\nRESULT:', 'ready to install' if ok_all[0] else 'NOT ready (see FAIL lines)')
    return ok_all[0]


def install():
    if not check():
        sys.exit('preflight failed - not installing')
    stamp = time.strftime('%m%d_%H%M%S')
    print(f'\n== install')
    print(run(f'test -d ~/livo_ws && mv ~/livo_ws ~/livo_ws.bak_{stamp} && echo "  existing ~/livo_ws -> ~/livo_ws.bak_{stamp}"; '
              f'for f in ss1_record_bag.py s1_build.sh; do test -f ~/$f && mv ~/$f ~/$f.bak_{stamp}; done; true').rstrip())
    s = c.open_sftp(); s.put(os.path.join(HERE, 'ss1_bundle.tgz'), '/tmp/ss1_bundle.tgz')
    s.put(os.path.join(HERE, 'ss1_calib_gen.py'), '/home/amov/ss1_calib_gen.py'); s.put(os.path.join(HERE, 'wait-net.conf'), '/tmp/wait-net.conf')
    s.put(os.path.join(HERE, '..', 's1', 'README_SS1.md'), '/home/amov/README_SS1.md')   # what is what on the device
    print(run('md5sum /tmp/ss1_bundle.tgz | cut -c1-32; cd ~ && tar xzf /tmp/ss1_bundle.tgz && rm /tmp/ss1_bundle.tgz && chmod +x ~/livo_ws/*.sh ~/s1_build.sh && '
              'mkdir -p ~/livo_ws/runs ~/bags ~/livo_ws/src/fast_livo2/Log/{pcd,result,Colmap,image} && echo "  unpacked ~/livo_ws, ~/ss1_record_bag.py, ~/s1_build.sh"').rstrip())
    # absolute paths baked into the build: the user name/home must be the same as on the first S1
    if run('test -x ~/livo_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping && echo y').strip() != 'y':
        # source-only bundle (deploy/make_bundle.sh of the release repo): build everything on the device
        print('  bundle has no prebuilt binaries -> full build on the device (Sophus + vikit + fast_livo, ~10 min)')
        out = run('bash ~/s1_build.sh 2>&1 | tail -6', 3600)
        print('    ' + out.strip().replace('\n', '\n    '))
    miss = run('source ~/livo_ws/env.sh; ldd ~/livo_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping 2>&1 | grep -E "not found|No such file"').strip()
    if miss:
        print(f'  prebuilt binary is missing libraries on this device:\n    {miss}\n  -> rebuilding on the device (several minutes)')
        print(run('rm -rf ~/livo_ws/build ~/livo_ws/install ~/livo_ws/log; bash ~/s1_build.sh 2>&1 | tail -8', 3600))
        miss = run('source ~/livo_ws/env.sh; ldd ~/livo_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping | grep "not found"').strip()
        if miss:
            sys.exit(f'still missing after rebuild:\n{miss}')
    print('  binary libraries: all found')
    # always (re)build fast_livo from the bundle's source, so the binary matches the source
    print('  building fast_livo on the device (a few minutes)...')
    out = run('COLCON_EXTRA="--packages-select fast_livo" bash ~/s1_build.sh 2>&1 | tail -5', 3600)
    print('    ' + out.strip().replace('\n', '\n    '))
    if 'Failed' in out or 'error' in out.lower() and 'finished' not in out.lower():
        sys.exit('fast_livo build failed - see ~/livo_ws/build_s1.log / the output above')
    print('  calibration:\n    ' + run('source /opt/ros/humble/setup.bash; python3 ~/ss1_calib_gen.py 2>&1', 90).strip().replace('\n', '\n    '))
    have = run('test -f /etc/systemd/system/ss_camera.service.d/wait-net.conf && cmp -s /tmp/wait-net.conf /etc/systemd/system/ss_camera.service.d/wait-net.conf && echo same').strip()
    if have != 'same':
        print(run(f'echo {PW} | sudo -S mkdir -p /etc/systemd/system/ss_camera.service.d && echo {PW} | sudo -S install -m 644 /tmp/wait-net.conf '
                  f'/etc/systemd/system/ss_camera.service.d/wait-net.conf && echo {PW} | sudo -S systemctl daemon-reload && '
                  f'echo "  installed ss_camera network-wait drop-in (active from next boot; driver not restarted)"').strip())
    else:
        print('  network-wait drop-in already installed')
    run('rm -f /tmp/wait-net.conf')
    print('\ninstall done -> next: python3 ss1_deploy.py test')


def test():
    print(f'== 25 s FAST-LIVO2 test on {HOST} (keep the device still)')
    if run('pgrep -f "[f]astlivo_mapping"').strip():
        sys.exit('FAST-LIVO2 is already running - stop it first (~/livo_ws/stop_fastlivo.sh)')
    c.exec_command('cd ~/livo_ws; setsid nohup ./start_fastlivo.sh > /dev/null 2>&1 < /dev/null &')
    time.sleep(25)
    log = run('cat ~/livo_ws/runs/onboard.log')
    diag = [l for l in log.split('\n') if '[diag]' in l]
    odom = run(f'source ~/livo_ws/env.sh; timeout 8 ros2 topic hz /aft_mapped_to_init 2>/dev/null | grep average | tail -1').strip()
    c.open_sftp().putfo(__import__('io').BytesIO(TF_PROBE.encode()), '/tmp/ss1_tf_probe.py')
    tfs = run('source ~/livo_ws/env.sh; python3 /tmp/ss1_tf_probe.py 2>&1 | tail -4; rm -f /tmp/ss1_tf_probe.py', 60)
    rgb = run('source ~/livo_ws/env.sh; timeout 8 ros2 topic hz /rgb_img/jpeg 2>/dev/null | grep average | tail -1').strip()
    c.exec_command('bash ~/livo_ws/stop_fastlivo.sh > /dev/null 2>&1'); time.sleep(8)
    run("pkill -9 -f '[f]astlivo_mapping'; pkill -9 -f '[b]in/ros2 launch fast_livo'; pkill -f '[s]s1_viz_relay.py'")
    errs = [l for l in log.split('\n') if re.search(r'\[ERROR\]|terminate called|Segmentation|exception|process has died', l)]
    item('FAST-LIVO2 started', bool(diag), diag[-1].split('[diag]')[-1].strip()[:110] if diag else 'no diag line in onboard.log', fatal=True)
    item('odometry /aft_mapped_to_init', 'average rate' in odom, odom or 'none', fatal=True)
    for line in tfs.strip().split('\n'):
        item('TF ' + line.split('|')[0].strip(), line.strip().endswith('OK'), line.split('|', 1)[-1].strip()[:120], fatal=True)
    item('RGB relay for PC rviz', 'average rate' in rgb, rgb or 'none')
    item('errors in log', not errs, '; '.join(errs[:2])[:110] or 'none', fatal=True)
    item('"not synced" warnings', log.count('not synced') == 0, str(log.count('not synced')))
    item('stopped cleanly', not run('pgrep -f "[f]astlivo_mapping"').strip(), '')
    print('\nRESULT:', 'deployment works' if ok_all[0] else 'PROBLEMS (see FAIL lines)')


{'check': check, 'install': install, 'test': test}.get(MODE, lambda: sys.exit(__doc__))()
