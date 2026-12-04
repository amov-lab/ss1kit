"""Runs ON S1. Records SS1 raw data to a rosbag2 (sqlite3) for offline FAST-LIVO2 / sync analysis.

- /ss1/camera1/lidar/point_cloud  sensor_msgs/PointCloud2  (raw, as published)
- /ss1/camera1/imu                sensor_msgs/Imu          (raw)
- /ss1/camera1/color/image_raw/compressed  sensor_msgs/CompressedImage (JPEG, header kept from the raw image)
- camera_info / extrinsics / calibration snapshot (once)

RGB raw is 1600x1300 bgr8 @20 Hz (~125 MB/s), too much for the board's disk, so it is JPEG-encoded in a thread pool.
All large topics are subscribed raw (serialized bytes): clouds/IMU are written as received, RGB is encoded from a
buffer view (no Python deserialization; that cost made the recorder drop IMU samples at 20 Hz RGB).

Optional algorithm outputs of FAST-LIVO2 running on S1 (algo=1), like the Odin1 bag's own odometry/SLAM topics:
- /aft_mapped_to_init (Odometry), /LIVO2/imu_propagate (Odometry, high rate), /cloud_registered (PointCloud2, RGB,
  camera_init frame), /tf, /tf_static (aft_mapped -> ss_imu -> ss_tof -> ss_rgb). Written raw (no Python deserialization), bag time = message header stamp like the sensors.
  /path is not recorded (every message repeats the whole trajectory; rebuild it from /aft_mapped_to_init).

Optional everything else the SS1 driver publishes (all=1): depth/amp images (raw, as published), depth camera_info,
depth_to_color / lidar_to_imu extrinsics, the driver calibration snapshot (/ss1/calibration/driver, msgs type: source
~/spacesense_ros_driver/install/setup.bash first).
Bag time = header stamp; latched/once-only messages get max(stamp, recording start) and any stamp more than 60 s away
from the wall clock is replaced by the wall clock, so one odd stamp can never stretch the bag (playback would stall).

Usage (S1, after sourcing ROS + venv with cv2):
  python3 ss1_record_bag.py <duration_s> <out_dir> [jpeg_quality=90] [img_every=1] [algo=0] [all=0]
Stops early (bag closed cleanly) when the file <out_dir>.stop appears (used by dual_record_start/stop.sh).
"""
import sys, os, time, threading, queue, struct
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import cv2
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2, Imu, Image, CameraInfo, CompressedImage
from geometry_msgs.msg import TransformStamped

DUR = float(sys.argv[1]); OUT = sys.argv[2]
Q = int(sys.argv[3]) if len(sys.argv) > 3 else 90
IMG_EVERY = int(sys.argv[4]) if len(sys.argv) > 4 else 1
ALGO = len(sys.argv) > 5 and sys.argv[5] == '1'
ALL = len(sys.argv) > 6 and sys.argv[6] == '1'
T_REC0 = time.time_ns()
NS = '/ss1/camera1'

writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=OUT, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
TOPICS = {
    f'{NS}/lidar/point_cloud': 'sensor_msgs/msg/PointCloud2',
    f'{NS}/imu': 'sensor_msgs/msg/Imu',
    f'{NS}/color/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
    f'{NS}/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    f'{NS}/extrinsics/lidar_to_color': 'geometry_msgs/msg/TransformStamped',
    f'{NS}/extrinsics/lidar_to_imu': 'geometry_msgs/msg/TransformStamped',
}
ALGO_TOPICS = {
    '/aft_mapped_to_init': 'nav_msgs/msg/Odometry',
    '/LIVO2/imu_propagate': 'nav_msgs/msg/Odometry',
    '/cloud_registered': 'sensor_msgs/msg/PointCloud2',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
}
ALL_RAW = {      # streamed, written raw (no decode)
    f'{NS}/depth/image_raw': 'sensor_msgs/msg/Image',
    f'{NS}/amp/image_raw': 'sensor_msgs/msg/Image',
}
ALL_ONCE = {     # latched / published once
    f'{NS}/depth/camera_info': 'sensor_msgs/msg/CameraInfo',
    f'{NS}/extrinsics/depth_to_color': 'geometry_msgs/msg/TransformStamped',
    '/ss1/calibration/driver': 'msgs/msg/CalibrationSnapshot',
}
if ALGO:
    TOPICS.update(ALGO_TOPICS)
if ALL:
    TOPICS.update(ALL_RAW); TOPICS.update(ALL_ONCE)
for i, (name, typ) in enumerate(TOPICS.items()):
    writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr'))

wq = queue.Queue()          # (topic, msg, t_ns) -> single writer thread (rosbag2 writer is not thread safe)
cnt = {k: 0 for k in TOPICS}; drops = {'img': 0}


def write_loop():
    while True:
        item = wq.get()
        if item is None:
            break
        topic, msg, t = item
        writer.write(topic, msg if isinstance(msg, (bytes, bytearray)) else serialize_message(msg), t)
        cnt[topic] += 1


wt = threading.Thread(target=write_loop, daemon=True); wt.start()
pool = ThreadPoolExecutor(max_workers=4)
inflight = [0]; lock = threading.Lock()


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


# ---- minimal little-endian CDR helpers (positions relative to the 4 B encapsulation), used to avoid Python
#      (de)serialization of large messages: clouds/IMU are written as received, RGB is JPEG-encoded from a buffer view
def _al(p, n):
    return 4 + ((p - 4 + n - 1) & ~(n - 1))


def parse_image(b):
    """serialized sensor_msgs/Image -> (header CDR bytes, stamp_ns, height, width, encoding, step, data memoryview)"""
    sec, nsec = struct.unpack_from('<iI', b, 4)
    p = 12; ln = struct.unpack_from('<I', b, p)[0]; p += 4 + ln                       # frame_id
    hdr = bytes(b[4:p])
    p = _al(p, 4); h, w = struct.unpack_from('<II', b, p); p += 8
    ln = struct.unpack_from('<I', b, p)[0]; enc = bytes(b[p + 4:p + 3 + ln]).decode(); p += 4 + ln
    p += 1; p = _al(p, 4); step = struct.unpack_from('<I', b, p)[0]; p += 4             # is_bigendian, step
    ln = struct.unpack_from('<I', b, p)[0]; p += 4
    return hdr, sec * 1_000_000_000 + nsec, h, w, enc, step, memoryview(b)[p:p + ln]


def compressed_cdr(hdr, fmt, data):
    """build a serialized sensor_msgs/CompressedImage from the original header bytes"""
    out = bytearray(b'\x00\x01\x00\x00'); out += hdr
    pad = (-(len(out) - 4)) % 4; out += b'\x00' * pad
    f = fmt.encode() + b'\x00'; out += struct.pack('<I', len(f)) + f
    pad = (-(len(out) - 4)) % 4; out += b'\x00' * pad
    out += struct.pack('<I', len(data)) + data
    return bytes(out)


rclpy.init()
n = rclpy.create_node('ss1_bag_recorder')
rel = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
t_start = [None]


def on_cloud(b):   # raw: written as received
    sec, nsec = struct.unpack_from('<iI', b, 4)
    wq.put((f'{NS}/lidar/point_cloud', b, sec * 1_000_000_000 + nsec))


def on_imu(b):     # raw
    sec, nsec = struct.unpack_from('<iI', b, 4)
    wq.put((f'{NS}/imu', b, sec * 1_000_000_000 + nsec))


img_i = [0]


def encode(b):
    try:
        hdr, t, h, w, enc, step, data = parse_image(b)
        a = np.frombuffer(data, np.uint8).reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        ok, buf = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, Q])   # releases the GIL
        wq.put((f'{NS}/color/image_raw/compressed', compressed_cdr(hdr, f'{enc}; jpeg compressed {enc}', buf.tobytes()), t))
    finally:
        with lock:
            inflight[0] -= 1


def on_img(m):
    img_i[0] += 1
    if img_i[0] % IMG_EVERY:
        return
    with lock:
        if inflight[0] >= 8:
            drops['img'] += 1
            return
        inflight[0] += 1
    pool.submit(encode, m)


def sane_t(t, latched=False):
    now = time.time_ns()
    if t <= 0 or abs(t - now) > 60_000_000_000:
        t = now
    return max(t, T_REC0) if latched else t


def raw_cb(topic):
    # serialized CDR: 4 B encapsulation, then the header stamp (int32 sec, uint32 nanosec) for Odometry/PointCloud2;
    # TFMessage starts with the transforms sequence length, its first TransformStamped header follows
    off = 8 if topic in ('/tf', '/tf_static') else 4
    def cb(b):
        try:
            sec, nsec = struct.unpack_from('<iI', b, off)
            t = sec * 1_000_000_000 + nsec
        except struct.error:
            t = 0
        wq.put((topic, b, sane_t(t, latched=(topic == '/tf_static'))))
    return cb


def raw_once_cb(topic):
    def cb(b):
        if topic in once:
            return
        once.add(topic)
        try:
            sec, nsec = struct.unpack_from('<iI', b, 4); t = sec * 1_000_000_000 + nsec
        except struct.error:
            t = 0
        wq.put((topic, b, sane_t(t, latched=True)))
    return cb


once = set()


def on_once(topic):
    def cb(m):
        if topic not in once:
            once.add(topic)
            h = m.header
            wq.put((topic, m, sane_t(stamp_ns(h), latched=True)))
    return cb


n.create_subscription(PointCloud2, f'{NS}/lidar/point_cloud', on_cloud, rel, raw=True)
n.create_subscription(Imu, f'{NS}/imu', on_imu, QoSProfile(depth=2000, reliability=ReliabilityPolicy.RELIABLE), raw=True)
n.create_subscription(Image, f'{NS}/color/image_raw', on_img, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE), raw=True)
n.create_subscription(CameraInfo, f'{NS}/color/camera_info', on_once(f'{NS}/color/camera_info'), rel)
n.create_subscription(TransformStamped, f'{NS}/extrinsics/lidar_to_color', on_once(f'{NS}/extrinsics/lidar_to_color'), tl)
n.create_subscription(TransformStamped, f'{NS}/extrinsics/lidar_to_imu', on_once(f'{NS}/extrinsics/lidar_to_imu'), tl)

if ALGO:
    from rosidl_runtime_py.utilities import get_message
    for name, typ in ALGO_TOPICS.items():
        qos = (QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if name == '/tf_static' else      # latched: published once at FAST-LIVO2 start
               QoSProfile(depth=2000 if 'imu' in name or name == '/tf' else 100, reliability=ReliabilityPolicy.RELIABLE))
        n.create_subscription(get_message(typ), name, raw_cb(name), qos, raw=True)

if ALL:
    from rosidl_runtime_py.utilities import get_message
    for name, typ in ALL_RAW.items():
        n.create_subscription(get_message(typ), name, raw_cb(name), QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE), raw=True)
    for name, typ in ALL_ONCE.items():
        n.create_subscription(get_message(typ), name, raw_once_cb(name), tl, raw=True)

print(f'recording {DUR}s -> {OUT}' + (' (+ FAST-LIVO2 outputs)' if ALGO else '') + (' (+ all driver topics)' if ALL else ''), flush=True)
def label(k):   # short, unique names for the progress line
    if k.endswith('/compressed'): return 'jpg'
    parts = k.strip('/').split('/')
    return parts[-1] if parts[-1] not in ('image_raw', 'camera_info') else f'{parts[-2]}_{parts[-1]}'


t0 = time.time(); last = t0
STOP = OUT.rstrip('/') + '.stop'
while time.time() - t0 < DUR and not os.path.exists(STOP):
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.time() - last > 5:
        last = time.time()
        print(f'  t={last - t0:5.1f}s ' + ' '.join(f'{label(k)}={v}' for k, v in cnt.items())
              + f' img_drop={drops["img"]} queue={wq.qsize()}', flush=True)
n.destroy_node()
pool.shutdown(wait=True)
wq.put(None); wt.join()
del writer
print('done', {label(k): v for k, v in cnt.items()}, 'img_drop', drops['img'], flush=True)
os._exit(0)
