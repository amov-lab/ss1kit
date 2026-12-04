#!/usr/bin/env python3
"""Make offline replay use the calibration of the device that RECORDED the bag (several SS1 units exist).

Reads /ss1/camera1/color/camera_info and /ss1/camera1/extrinsics/lidar_to_color from the bag and writes
  <ss1_cfg_out>   : copy of <ss1_cfg_in> with Rcl/Pcl replaced
  <camera_cfg_out>: camera yaml (EquidistantCamera, scale 0.5) from camera_info
If the bag lacks either topic, the input configs are copied unchanged (and a note is printed).
usage: python3 bag_calib.py <bag_dir> <ss1_cfg_in> <ss1_cfg_out> <camera_cfg_in> <camera_cfg_out>
"""
import sys, glob, math, re, shutil, sqlite3
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

BAG, S_IN, S_OUT, C_IN, C_OUT = sys.argv[1:6]
NS = '/ss1/camera1'
msgs = {}
for db in sorted(glob.glob(f'{BAG}/*.db3')):
    c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    for name, T in ((f'{NS}/color/camera_info', CameraInfo), (f'{NS}/extrinsics/lidar_to_color', TransformStamped)):
        if name in msgs: continue
        r = c.execute('select m.data from messages m join topics t on m.topic_id=t.id where t.name=? limit 1', (name,)).fetchone()
        if r: msgs[name] = deserialize_message(r[0], T)
ci, lc = msgs.get(f'{NS}/color/camera_info'), msgs.get(f'{NS}/extrinsics/lidar_to_color')
# driver >= 7fa6798: own TF tree (<base> -> lidar) in the bag's /tf_static
drv = None
for db in sorted(glob.glob(f'{BAG}/*.db3')):
    c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    for (b,) in c.execute("select m.data from messages m join topics t on m.topic_id=t.id where t.name='/tf_static'"):
        for tr in deserialize_message(b, TFMessage).transforms:
            if tr.child_frame_id == 'lidar': drv = tr
if lc is not None and (lc.header.frame_id, lc.child_frame_id) not in (('ss_rgb', 'ss_tof'), ('camera_color', 'lidar')):
    lc = None
if ci is None or lc is None or ci.distortion_model != 'equidistant':
    shutil.copy(S_IN, S_OUT); shutil.copy(C_IN, C_OUT)
    print('bag_calib: bag has no usable camera_info/lidar_to_color -> default config calibration'); sys.exit(0)

q = lc.transform.rotation; x, y, z, w = q.x, q.y, q.z, q.w; nq = math.sqrt(x * x + y * y + z * z + w * w); x, y, z, w = x / nq, y / nq, z / nq, w / nq
R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
t = lc.transform.translation
s = open(S_IN).read()
s = re.sub(r'^      Rcl: \[[^\]]*\]\n', f"      Rcl: [{R[0][0]: .8f}, {R[0][1]: .8f}, {R[0][2]: .8f},\n            {R[1][0]: .8f}, {R[1][1]: .8f}, {R[1][2]: .8f},\n"
           f"            {R[2][0]: .8f}, {R[2][1]: .8f}, {R[2][2]: .8f}]\n", s, count=1, flags=re.M)
s = re.sub(r'^      Pcl: \[[^\]]*\]\n', f'      Pcl: [{t.x:.8f}, {t.y:.8f}, {t.z:.8f}]\n', s, count=1, flags=re.M)
if drv is not None and re.search(r'^      tf_driver_base: ', s, flags=re.M):
    r, tt = drv.transform.rotation, drv.transform.translation
    s = re.sub(r'^(      tf_driver_base: )"[^"]*"', rf'\1"{drv.header.frame_id}"', s, count=1, flags=re.M)
    s = re.sub(r'^(      tf_driver_base_to_lidar_q: )\[[^\]]*\]', rf'\1[{r.x:.9f}, {r.y:.9f}, {r.z:.9f}, {r.w:.9f}]', s, count=1, flags=re.M)
    s = re.sub(r'^(      tf_driver_base_to_lidar_t: )\[[^\]]*\]', rf'\1[{tt.x:.9f}, {tt.y:.9f}, {tt.z:.9f}]', s, count=1, flags=re.M)
open(S_OUT, 'w').write(s)
open(C_OUT, 'w').write(f"""# from bag {BAG} (/ss1/camera1/color/camera_info), written by bag_calib.py
/**:
  ros__parameters:
    camera:
      cam_model: EquidistantCamera
      cam_width: {ci.width}
      cam_height: {ci.height}
      scale: 0.5
      cam_fx: {ci.k[0]!r}
      cam_fy: {ci.k[4]!r}
      cam_cx: {ci.k[2]!r}
      cam_cy: {ci.k[5]!r}
      k1: {ci.d[0]!r}
      k2: {ci.d[1]!r}
      k3: {ci.d[2]!r}
      k4: {ci.d[3]!r}
""")
same = abs(ci.k[0] - 802.6776733398438) < 1e-6
print(f'bag_calib: calibration from bag ({"first S1" if same else "OTHER device"}{", driver TF tree under " + drv.header.frame_id if drv is not None else ""}): fx {ci.k[0]:.3f} cx {ci.k[2]:.3f} cy {ci.k[5]:.3f}, '
      f'lidar->cam t [{t.x * 1000:+.2f} {t.y * 1000:+.2f} {t.z * 1000:+.2f}] mm')
