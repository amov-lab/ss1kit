#!/usr/bin/env python3
"""Write THIS SS1's own camera intrinsics and lidar->camera extrinsic into the FAST-LIVO2 config.

Sources (published by the SS1 driver of the device this runs on):
  /ss1/camera1/color/camera_info              -> camera_ss1.yaml  (K, equidistant D k1..k4, width/height)
  /ss1/camera1/extrinsics/lidar_to_color      -> ss1.yaml Rcl/Pcl (frame_id ss_rgb, child ss_tof: p_C = R(q) p_L + t)
Lidar->IMU (extrinsic_T/R) is NOT touched (same module design; the driver does not publish it).
Driver frame names: <= 26991e3 ss_rgb <- ss_tof (no TF tree);  >= 7fa6798 camera_color <- lidar plus its own /tf_static
(camera_link -> lidar/camera_color/camera_depth). For the latter publish.tf_driver_base is set to the driver's root and
tf_driver_base_to_lidar_q/t to its camera_link -> lidar transform, so FAST-LIVO2 hangs the driver tree under ss_imu.

Patched files (a .bak_<time> copy of each is kept):
  ~/livo_ws/src/fast_livo2/config/{ss1.yaml,camera_ss1.yaml}
  ~/livo_ws/install/fast_livo/share/fast_livo/config/{ss1.yaml,camera_ss1.yaml}
usage (on the SS1): source /opt/ros/humble/setup.bash; python3 ss1_calib_gen.py [--dry-run | --if-changed]
  --if-changed  write (and back up) only when this device's calibration differs from the config; the start scripts
                run this before every FAST-LIVO2 start, so one system image works on every unit
"""
import sys, os, re, time, math, shutil
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

DRY = '--dry-run' in sys.argv
IF_CHANGED = '--if-changed' in sys.argv
NS = '/ss1/camera1'
HOME = os.path.expanduser('~')
DIRS = [f'{HOME}/livo_ws/src/fast_livo2/config', f'{HOME}/livo_ws/install/fast_livo/share/fast_livo/config']

rclpy.init(); n = rclpy.create_node('ss1_calib_gen')
got = {}
n.create_subscription(CameraInfo, f'{NS}/color/camera_info', lambda m: got.setdefault('ci', m),
                      QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(CameraInfo, f'{NS}/color/camera_info', lambda m: got.setdefault('ci', m),
                      QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
n.create_subscription(TransformStamped, f'{NS}/extrinsics/lidar_to_color', lambda m: got.setdefault('lc', m),
                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
def on_tf(m):
    for tr in m.transforms:
        got.setdefault('tf', {})[(tr.header.frame_id, tr.child_frame_id)] = tr
n.create_subscription(TFMessage, '/tf_static', on_tf,
                      QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
t0 = time.time()
while time.time() - t0 < 20 and not ('ci' in got and 'lc' in got and time.time() - t0 > 3):
    rclpy.spin_once(n, timeout_sec=0.1)
if 'ci' not in got or 'lc' not in got:
    sys.exit(f'ERROR: did not receive {[k for k in ("camera_info", "lidar_to_color") if {"camera_info": "ci", "lidar_to_color": "lc"}[k] not in got]} '
             f'within 20 s - is ss_camera.service running?')
ci, lc = got['ci'], got['lc']

# ---- sanity
if ci.distortion_model != 'equidistant' or len(ci.d) < 4:
    sys.exit(f'ERROR: camera_info distortion_model={ci.distortion_model!r}, d={list(ci.d)}: expected equidistant k1..k4')
if (ci.width, ci.height) != (1600, 1300):
    print(f'WARNING: camera is {ci.width}x{ci.height}, not 1600x1300 (config is written with the actual size)')
FR = (lc.header.frame_id, lc.child_frame_id)
if FR not in (('ss_rgb', 'ss_tof'), ('camera_color', 'lidar')):
    sys.exit(f'ERROR: lidar_to_color frames {FR[0]} <- {FR[1]}, expected ss_rgb <- ss_tof or camera_color <- lidar')
drv_base = ''; drv_q = [0.5, -0.5, 0.5, -0.5]; drv_t = [0.0, 0.0, 0.0]
if FR == ('camera_color', 'lidar'):
    bl = [tr for (pa, ch), tr in got.get('tf', {}).items() if ch == 'lidar']
    if not bl:
        sys.exit('ERROR: new driver frames but no /tf_static transform <base> -> lidar received')
    tr = bl[0]; drv_base = tr.header.frame_id
    r = tr.transform.rotation; tt = tr.transform.translation
    drv_q = [r.x, r.y, r.z, r.w]; drv_t = [tt.x, tt.y, tt.z]
    print(f'driver TF tree: {drv_base} -> lidar q {[round(v, 6) for v in drv_q]} t {[round(v, 6) for v in drv_t]}')
q = lc.transform.rotation; x, y, z, w = q.x, q.y, q.z, q.w
nq = math.sqrt(x * x + y * y + z * z + w * w); x, y, z, w = x / nq, y / nq, z / nq, w / nq
R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
t = lc.transform.translation; P = [t.x, t.y, t.z]
ang = math.degrees(2 * math.acos(min(1.0, abs(w)))); tn = math.sqrt(sum(v * v for v in P))
if ang > 10 or tn > 0.2:
    sys.exit(f'ERROR: implausible lidar->color extrinsic (rotation {ang:.2f} deg, translation {tn * 100:.1f} cm)')
fx, fy, cx, cy = ci.k[0], ci.k[4], ci.k[2], ci.k[5]

cam_yaml = f"""# SS1 RGB: {ci.width}x{ci.height} {''}Kannala-Brandt / equidistant fisheye (/ss1/camera1/color/camera_info, distortion_model=equidistant)
# generated by ss1_calib_gen.py on {time.strftime('%Y-%m-%d %H:%M:%S')} from this device's driver
/**:
  ros__parameters:
    camera:
      cam_model: EquidistantCamera
      cam_width: {ci.width}
      cam_height: {ci.height}
      scale: 0.5
      cam_fx: {fx!r}
      cam_fy: {fy!r}
      cam_cx: {cx!r}
      cam_cy: {cy!r}
      k1: {ci.d[0]!r}
      k2: {ci.d[1]!r}
      k3: {ci.d[2]!r}
      k4: {ci.d[3]!r}
"""
rcl = (f"      Rcl: [{R[0][0]: .8f}, {R[0][1]: .8f}, {R[0][2]: .8f},\n"
       f"            {R[1][0]: .8f}, {R[1][1]: .8f}, {R[1][2]: .8f},\n"
       f"            {R[2][0]: .8f}, {R[2][1]: .8f}, {R[2][2]: .8f}]\n")
pcl = f"      Pcl: [{P[0]:.8f}, {P[1]:.8f}, {P[2]:.8f}]\n"
RE_RCL = re.compile(r'^      Rcl: \[[^\]]*\]\n', re.M)
RE_PCL = re.compile(r'^      Pcl: \[[^\]]*\]\n', re.M)


def old_vals(txt):
    m1, m2 = RE_RCL.search(txt), RE_PCL.search(txt)
    nums = lambda s: [float(v) for v in re.findall(r'[-+]?\d*\.\d+(?:[eE][-+]?\d+)?|[-+]?\d+(?:[eE][-+]?\d+)?', s.split('[', 1)[1])]
    return (nums(m1.group(0)) if m1 else None), (nums(m2.group(0)) if m2 else None)


print(f'camera_info: {ci.width}x{ci.height} fx {fx:.3f} fy {fy:.3f} cx {cx:.3f} cy {cy:.3f} k1..k4 {[round(v, 6) for v in ci.d[:4]]}')
print(f'lidar_to_color: rotation {ang:.3f} deg, t [{P[0] * 1000:+.2f} {P[1] * 1000:+.2f} {P[2] * 1000:+.2f}] mm')
stamp = time.strftime('%m%d_%H%M%S')
for d in DIRS:
    sp, cp = f'{d}/ss1.yaml', f'{d}/camera_ss1.yaml'
    if not os.path.exists(sp):
        print(f'skip {d} (no ss1.yaml)'); continue
    s = open(sp).read()
    if not (RE_RCL.search(s) and RE_PCL.search(s)):
        sys.exit(f'ERROR: Rcl/Pcl lines not found in {sp}')
    oR, oP = old_vals(s)
    if oR and oP:
        dP = math.sqrt(sum((a - b) ** 2 for a, b in zip(oP, P))) * 1000
        # rotation difference angle from trace(R_old^T R_new)
        tr = sum(oR[3 * i + j] * R[i][j] for i in range(3) for j in range(3))
        dA = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        print(f'{sp}: change vs previous config: rotation {dA:.3f} deg, translation {dP:.2f} mm')
    oc = open(cp).read() if os.path.exists(cp) else ''
    m = re.search(r'cam_fx: ([\d.]+)', oc)
    if m: print(f'{cp}: fx {float(m.group(1)):.3f} -> {fx:.3f}')
    if DRY:
        continue
    s0 = s
    s = RE_PCL.sub(pcl, RE_RCL.sub(rcl, s))
    s = re.sub(r'^(      tf_driver_base: )"[^"]*"', rf'\1"{drv_base}"', s, count=1, flags=re.M)
    s = re.sub(r'^(      tf_driver_base_to_lidar_q: )\[[^\]]*\]', r'\1[' + ', '.join(f'{v:.9f}' for v in drv_q) + ']', s, count=1, flags=re.M)
    s = re.sub(r'^(      tf_driver_base_to_lidar_t: )\[[^\]]*\]', r'\1[' + ', '.join(f'{v:.9f}' for v in drv_t) + ']', s, count=1, flags=re.M)
    if drv_base and 'tf_driver_base: "' + drv_base not in s:
        sys.exit(f'ERROR: {sp} has no publish.tf_driver_base entry (old config) - cannot attach the driver TF tree')
    nogen = lambda t: re.sub(r'^# generated by ss1_calib_gen\.py on [^\n]*\n', '', t, flags=re.M)   # ignore the timestamp line
    if IF_CHANGED and s == s0 and nogen(cam_yaml) == nogen(oc):
        print(f'unchanged: {sp}, {cp}'); continue
    for p in (sp, cp):
        if os.path.exists(p) and not os.path.islink(p): shutil.copy2(p, f'{p}.bak_{stamp}')
    s = s.replace('# Lidar(ss_tof) -> RGB(ss_rgb): p_C = Rcl * p_L + Pcl',
                  f'# Lidar(ss_tof) -> RGB(ss_rgb): p_C = Rcl * p_L + Pcl   [this device, ss1_calib_gen.py {stamp}]', 1) \
        if '[this device' not in s else re.sub(r'\[this device, ss1_calib_gen\.py \d+_\d+\]', f'[this device, ss1_calib_gen.py {stamp}]', s)
    open(sp, 'w').write(s); open(cp, 'w').write(cam_yaml)
    print(f'written: {sp}, {cp}')
print('dry run - nothing written' if DRY else 'done')
n.destroy_node(); rclpy.shutdown()
