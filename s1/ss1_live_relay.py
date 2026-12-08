"""Runs ON S1. Relays SS1 driver topics to the network for live FAST-LIVO2 on the local PC.

Why: the driver's DDS participant is not reachable from other hosts (started before eth0 was up), and raw RGB
(1600x1300 bgr8 @20 Hz = ~125 MB/s) does not fit even a gigabit link (~110 MB/s usable).

Two modes:
  raw  (gigabit link, default)
    /ss1/camera1/lidar/point_cloud -> /ss1_relay/lidar/point_cloud      x,y,z,intensity,timestamp (24 B/pt), all points  ~8 MB/s
    /ss1/camera1/imu               -> /ss1_relay/imu                    as is
    /ss1/camera1/color/image_raw   -> /ss1_relay/color/image_raw        resized x0.5 -> 800x650 bgr8, uncompressed     ~31 MB/s @20 Hz
  jpeg (100 Mbit link)
    cloud as above but every 2nd point (~4 MB/s); image -> /ss1_relay/color/image_raw/compressed (800x650 JPEG, ~1 MB/s)
Headers (stamps) are kept. FAST-LIVO2 camera config stays 1600x1300 / scale 0.5: an 800x650 input is used directly
(FAST-LIVO2 resizes to 800x650 internally anyway, so raw mode is lossless w.r.t. what the algorithm sees).

Low latency design (the old single-threaded version let one 6 MB image callback block the cloud and IMU by up to ~1 s):
  * all subscriptions are raw (serialized CDR bytes): no Python (de)serialization of the 6 MB images / 2 MB clouds;
    IMU bytes are republished untouched; image and cloud are parsed / rebuilt directly as CDR with numpy
  * start_relay.sh runs IMU, cloud and image as three separate single-threaded processes (part=imu / cloud / img):
    true parallelism without a shared GIL; measured on S1 this beats one process with rclpy's MultiThreadedExecutor
    (whose per-callback overhead and GIL contention doubled the cloud callback time: 21.5 vs 10.9 ms)
  * part=all (one process) still works: MultiThreadedExecutor, one mutually exclusive callback group per topic

Usage: ~/.venvs/spirecv/bin/python ss1_live_relay.py [key=value ...]
  mode=raw|jpeg  part=all|imu,cloud,img (comma list)  threads=4 for part=all, else 1  scale=0.5  cloud_step=1 (raw) / 2 (jpeg)  q=90 (jpeg quality)  img_every=1
"""
import sys, struct, threading, time
import numpy as np, cv2, rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor, ExternalShutdownException
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, Imu, Image, CompressedImage

A = dict(a.split('=', 1) for a in sys.argv[1:])
MODE = A.get('mode', 'raw')
PART = A.get('part', 'all')
assert MODE in ('raw', 'jpeg'), MODE
PARTS = {'imu', 'cloud', 'img'} if PART == 'all' else set(PART.replace('lidar', 'imu,cloud').split(','))
assert PARTS <= {'imu', 'cloud', 'img'}, PART
SC = float(A.get('scale', 0.5))
CLOUD_STEP = int(A.get('cloud_step', 1 if MODE == 'raw' else 2))   # keep every Nth point
Q = int(A.get('q', 90))
IMG_EVERY = int(A.get('img_every', 1))
THREADS = int(A.get('threads', 4 if len(PARTS) > 1 else 1))   # executor threads (1 = single-threaded executor)
DO_IMU, DO_CLOUD, DO_IMG = 'imu' in PARTS, 'cloud' in PARTS, 'img' in PARTS


# ---------------- minimal little-endian CDR reader / writer (positions are relative to the 4 B encapsulation) -----
class Rd:
    def __init__(self, b):
        self.b = b; self.p = 4

    def al(self, n):
        self.p = 4 + ((self.p - 4 + n - 1) & ~(n - 1))

    def u32(self):
        self.al(4); v = struct.unpack_from('<I', self.b, self.p)[0]; self.p += 4; return v

    def u8(self):
        v = self.b[self.p]; self.p += 1; return v

    def string(self):
        n = self.u32(); s = bytes(self.b[self.p:self.p + n - 1]).decode(); self.p += n; return s

    def blob(self):  # sequence<uint8> -> memoryview (no copy)
        n = self.u32(); v = memoryview(self.b)[self.p:self.p + n]; self.p += n; return v

    def header(self):  # std_msgs/Header -> raw CDR bytes of it (stamp + frame_id), reused verbatim on output
        s = self.p; self.p += 8; self.string(); return bytes(self.b[s:self.p])


class Wr:
    def __init__(self):
        self.parts = [b'\x00\x01\x00\x00']; self.n = 0   # CDR_LE encapsulation

    def _put(self, b):
        self.parts.append(b); self.n += len(b)

    def al(self, k):
        pad = (-self.n) % k
        if pad:
            self._put(b'\x00' * pad)

    def u32(self, v):
        self.al(4); self._put(struct.pack('<I', v))

    def u8(self, v):
        self._put(bytes((v,)))

    def string(self, s):
        e = s.encode() + b'\x00'; self.u32(len(e)); self._put(e)

    def raw(self, b):  # already aligned CDR fragment starting at a 4 B boundary (e.g. a header)
        self.al(4); self._put(b)

    def blob(self, b):
        self.u32(len(b)); self._put(b)

    def bytes(self):
        return b''.join(self.parts)


# ---------------- node ----------------
rclpy.init()
n = rclpy.create_node('ss1_live_relay_' + '_'.join(sorted(PARTS)))
rel = lambda d: QoSProfile(depth=d, reliability=ReliabilityPolicy.RELIABLE)
stats = {'img': 0, 'drop': 0, 'cloud': 0, 'imu': 0, 'cloud_ms': 0.0, 'img_ms': 0.0}  # *_ms: mean callback time
slock = threading.Lock()


def bump(k, t0=None):
    with slock:
        stats[k] += 1
        if t0 is not None:   # running mean of the callback duration
            stats[k + '_ms'] += ((time.perf_counter() - t0) * 1e3 - stats[k + '_ms']) / min(stats[k], 50)


# ---- IMU: republish the serialized bytes as they are
if DO_IMU:
    p_imu = n.create_publisher(Imu, '/ss1_relay/imu', rel(400))

    def on_imu(b):
        p_imu.publish(b); bump('imu')

    n.create_subscription(Imu, '/ss1/camera1/imu', on_imu, rel(400), raw=True,
                          callback_group=MutuallyExclusiveCallbackGroup())

# ---- cloud: parse PointCloud2 CDR, keep x,y,z,intensity,timestamp (48 -> 24 B/pt), rebuild CDR
if DO_CLOUD:
    p_cloud = n.create_publisher(PointCloud2, '/ss1_relay/lidar/point_cloud', rel(10))
    F32, U32, F64 = 7, 6, 8   # sensor_msgs/PointField datatypes
    OUT_FIELDS = [('x', 0, F32, '<f4'), ('y', 4, F32, '<f4'), ('z', 8, F32, '<f4'),
                  ('intensity', 12, U32, '<u4'), ('timestamp', 16, F64, '<f8')]
    PACK = np.dtype({'names': [f[0] for f in OUT_FIELDS], 'formats': [f[3] for f in OUT_FIELDS],
                     'offsets': [f[1] for f in OUT_FIELDS], 'itemsize': 24})

    def on_cloud(b):
        t0 = time.perf_counter()
        r = Rd(b); hdr = r.header()
        height, width = r.u32(), r.u32()
        fields = {}
        for _ in range(r.u32()):
            name = r.string(); off = r.u32(); dt = r.u8(); r.u32(); fields[name] = (off, dt)
        r.u8(); step = r.u32(); r.u32()   # is_bigendian, point_step, row_step
        data = r.blob(); is_dense = r.u8()
        src = np.frombuffer(data, np.uint8).reshape(-1, step)[::CLOUD_STEP]
        # intensity: uint32 (driver <= 26991e3) or float32 (>= b17c894): copied as 4 raw bytes, datatype kept from the source
        int_dt = fields['intensity'][1]
        if all(fields.get(name, (None,))[0] == off for name, off, _, _ in OUT_FIELDS):
            out = np.ascontiguousarray(src[:, :24])   # fast path: source starts with x,y,z,intensity,timestamp (driver 47b1f82)
        else:
            out = np.empty(len(src), PACK)
            for name, _, _, t in OUT_FIELDS:
                o = fields[name][0]; out[name] = src[:, o:o + np.dtype(t).itemsize].copy().view(t)[:, 0]
        w = Wr(); w.raw(hdr); w.u32(1); w.u32(len(out)); w.u32(len(OUT_FIELDS))
        for name, off, dt, _ in OUT_FIELDS:
            w.string(name); w.u32(off); w.u8(int_dt if name == 'intensity' else dt); w.u32(1)
        w.u8(0); w.u32(24); w.u32(24 * len(out)); w.blob(out.tobytes()); w.u8(is_dense)
        p_cloud.publish(w.bytes()); bump('cloud', t0)

    n.create_subscription(PointCloud2, '/ss1/camera1/lidar/point_cloud', on_cloud, rel(10), raw=True,
                          callback_group=MutuallyExclusiveCallbackGroup())

# ---- image: parse Image CDR header + pixel view, resize (GIL released), publish raw Image or JPEG
if DO_IMG:
    if MODE == 'raw':
        p_img = n.create_publisher(Image, '/ss1_relay/color/image_raw', rel(5))
    else:
        p_img = n.create_publisher(CompressedImage, '/ss1_relay/color/image_raw/compressed', rel(10))
    img_i = [0]

    def on_img(b):
        img_i[0] += 1
        if img_i[0] % IMG_EVERY:
            return
        t0 = time.perf_counter()
        r = Rd(b); hdr = r.header()
        h, wd = r.u32(), r.u32(); enc = r.string(); r.u8(); step = r.u32(); data = r.blob()
        if enc not in ('bgr8', 'rgb8'):
            bump('drop'); return
        a = np.frombuffer(data, np.uint8).reshape(h, step)[:, :wd * 3].reshape(h, wd, 3)
        if SC != 1.0:
            a = cv2.resize(a, None, fx=SC, fy=SC, interpolation=cv2.INTER_AREA)
        w = Wr(); w.raw(hdr)
        if MODE == 'raw':
            w.u32(a.shape[0]); w.u32(a.shape[1]); w.string(enc); w.u8(0); w.u32(a.shape[1] * 3)
            w.blob(np.ascontiguousarray(a).tobytes())
        else:
            ok, jb = cv2.imencode('.jpg', a if enc == 'bgr8' else a[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, Q])
            w.string('bgr8; jpeg compressed bgr8'); w.blob(jb.tobytes())
        p_img.publish(w.bytes()); bump('img', t0)

    # depth 5: depth 2 lost ~25% of the 20 Hz frames (6 MB images arrive as many DDS fragments, in bursts)
    n.create_subscription(Image, '/ss1/camera1/color/image_raw', on_img, rel(5), raw=True,
                          callback_group=MutuallyExclusiveCallbackGroup())

n.create_timer(5.0, lambda: print('relay', PART, {k: round(v, 1) for k, v in stats.items() if v}, flush=True), callback_group=MutuallyExclusiveCallbackGroup())
print(f'ss1_live_relay running: mode={MODE} part={PART} threads={THREADS} scale={SC} cloud_step={CLOUD_STEP} img_every={IMG_EVERY}'
      + (f' q={Q}' if MODE == 'jpeg' else ''), flush=True)
ex = MultiThreadedExecutor(num_threads=THREADS) if THREADS > 1 else SingleThreadedExecutor(); ex.add_node(n)
try:
    ex.spin()
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    ex.shutdown(); n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
