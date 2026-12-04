#!/usr/bin/env python3
"""Runs ON S1 next to FAST-LIVO2 for the web viewer: accumulate /cloud_registered (camera_init frame, x y z rgb) into a
voxel-downsampled colored map and publish only what is NEW, so a browser can build the map incrementally.

- every voxel (VOX m) keeps the first point's position and the MEAN color of all colored observations;\n  it is published once it has 3 colored observations or is 3 s old (first observations are often far/blurred);
- every 1/PUB_HZ s the voxels that appeared since the last tick are published on /map_delta
  (PointCloud2, frame camera_init, fields x y z rgb float32 = 16 B/point);
- the whole map is written to SNAP (default /dev/shm/ss1_map_full.bin) every SNAP_S seconds, atomically, so a browser that
  connects later (or reconnects) fetches the full map once over HTTP and then continues with the deltas.
  File layout: b'SS1MAP1\\0' | int64 session (start time, ns) | int64 n | n x (f32 x, f32 y, f32 z, u32 rgb)
Usage: python3 ss1_map_accum.py [voxel_m=0.05] [pub_hz=1.0] [max_points=3000000] [snap=/dev/shm/ss1_map_full.bin] [snap_s=2.0]
"""
import os, sys, time, struct, numpy as np, rclpy, rclpy.executors
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

VOX = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
PUB_HZ = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
MAXP = int(sys.argv[3]) if len(sys.argv) > 3 else 3_000_000
SNAP = sys.argv[4] if len(sys.argv) > 4 else '/dev/shm/ss1_map_full.bin'
SNAP_S = float(sys.argv[5]) if len(sys.argv) > 5 else 2.0
NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
PT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
SESSION = time.time_ns()

rclpy.init(); node = rclpy.create_node('ss1_map_accum')
pub = node.create_publisher(PointCloud2, '/map_delta', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
# global map, sorted by voxel key: first point's position, running color sum + count (colored observations only),
# birth time, published flag. A voxel is published once (MIN_OBS colored observations or PUB_DELAY s old) with the
# MEAN color: the first observation alone is often far, oblique or motion-blurred.
MIN_OBS, PUB_DELAY = 3, 3.0
keys = np.zeros(0, np.int64); xyz = np.zeros((0, 3), np.float32); csum = np.zeros((0, 3), np.float32)
cnt = np.zeros(0, np.uint16); born = np.zeros(0, np.float64); done = np.zeros(0, bool)
pend = []; stamp = [None]; st = {'clouds': 0, 'last_snap': 0.0, 'dirty': False}


def vkey(x, y, z):
    i = np.floor(np.stack([x, y, z], 1) / VOX).astype(np.int64) + (1 << 20)   # +-52 km at 5 cm
    return (i[:, 0] << 42) | (i[:, 1] << 21) | i[:, 2]


def aggregate(k, p, c, n):
    """per voxel: first position, sum of colors, number of colored observations"""
    u, first, inv = np.unique(k, return_index=True, return_inverse=True)
    s = np.stack([np.bincount(inv, weights=c[:, j], minlength=len(u)) for j in range(3)], 1).astype(np.float32)
    return u, p[first], s, np.bincount(inv, weights=n, minlength=len(u)).astype(np.float64)


def on_cloud(m):
    dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields],
                   'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt)
    a = a[np.isfinite(a['x']) & np.isfinite(a['y']) & np.isfinite(a['z'])]
    p = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float32)
    rgb = np.ascontiguousarray(a['rgb']).view('<u4') if 'rgb' in a.dtype.names and a['rgb'].dtype.itemsize == 4 else np.zeros(len(a), np.uint32)
    colored = (rgb & 0xFFFFFF) != 0                      # black = not seen by the camera: not a color sample
    c = np.stack([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], 1).astype(np.float32) * colored[:, None]
    pend.append(aggregate(vkey(p[:, 0], p[:, 1], p[:, 2]), p, c, colored.astype(np.float64)))
    stamp[0] = m.header.stamp; st['clouds'] += 1


def packed(sel):
    """voxels -> (x, y, z, rgb) with the mean color"""
    out = np.empty(int(sel.sum()) if sel.dtype == bool else len(sel), PT)
    out['x'], out['y'], out['z'] = xyz[sel, 0], xyz[sel, 1], xyz[sel, 2]
    mean = np.clip(np.rint(csum[sel] / np.maximum(cnt[sel], 1)[:, None]), 0, 255).astype(np.uint32)
    out['rgb'] = (mean[:, 0] << 16) | (mean[:, 1] << 8) | mean[:, 2]
    return out


def write_snapshot():
    snap = packed(done)                                  # only what was already sent as deltas (no duplicates)
    tmp = SNAP + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(b'SS1MAP1\0' + struct.pack('<qq', SESSION, len(snap))); f.write(snap.tobytes())
    os.replace(tmp, SNAP); st['last_snap'] = time.time(); st['dirty'] = False


def tick():
    global keys, xyz, csum, cnt, born, done
    now = time.time()
    if pend:
        k = np.concatenate([b[0] for b in pend]); p = np.concatenate([b[1] for b in pend])
        s = np.concatenate([b[2] for b in pend]); n = np.concatenate([b[3] for b in pend]); pend.clear()
        k, p, s, n = aggregate(k, p, s, n)               # merge the batches of this tick
        if len(keys):
            j = np.minimum(np.searchsorted(keys, k), len(keys) - 1)
            old = keys[j] == k
        else:
            j = np.zeros(len(k), np.int64); old = np.zeros(len(k), bool)
        csum[j[old]] += s[old]
        cnt[j[old]] = np.minimum(cnt[j[old]].astype(np.int64) + n[old].astype(np.int64), 60000).astype(np.uint16)
        new = ~old
        room = max(MAXP - len(keys), 0)
        if new.sum() > room:
            new[np.nonzero(new)[0][room:]] = False
        if new.any():
            keys = np.concatenate([keys, k[new]]); xyz = np.concatenate([xyz, p[new]]); csum = np.concatenate([csum, s[new]])
            cnt = np.concatenate([cnt, np.minimum(n[new], 60000).astype(np.uint16)])
            born = np.concatenate([born, np.full(int(new.sum()), now)]); done = np.concatenate([done, np.zeros(int(new.sum()), bool)])
            o = np.argsort(keys, kind='stable')
            keys, xyz, csum, cnt, born, done = keys[o], xyz[o], csum[o], cnt[o], born[o], done[o]
    ready = ~done & ((cnt >= MIN_OBS) | (now - born >= PUB_DELAY))
    if ready.any():
        d = packed(ready); done[ready] = True
        msg = PointCloud2(height=1, width=len(d), fields=FIELDS, is_bigendian=False, point_step=16,
                          row_step=16 * len(d), is_dense=True, data=d.tobytes())
        msg.header.frame_id = 'camera_init'
        if stamp[0] is not None: msg.header.stamp = stamp[0]
        pub.publish(msg); st['dirty'] = True
    if st['dirty'] and now - st['last_snap'] >= SNAP_S:
        write_snapshot()


write_snapshot()
node.create_timer(1.0 / PUB_HZ, tick)
node.create_subscription(PointCloud2, '/cloud_registered', on_cloud, QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
node.create_timer(10.0, lambda: print(f'map_accum: {st["clouds"]} clouds, {len(keys)} voxels ({VOX * 100:.0f} cm), {int(done.sum())} sent, mean obs {cnt.mean() if len(cnt) else 0:.1f}', flush=True))
print(f'ss1_map_accum: /cloud_registered -> /map_delta + {SNAP}, voxel {VOX} m, {PUB_HZ} Hz, session {SESSION}', flush=True)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
finally:
    try: write_snapshot()
    except Exception: pass
