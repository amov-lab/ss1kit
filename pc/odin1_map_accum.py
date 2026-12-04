#!/usr/bin/env python3
"""Accumulate Odin1's SLAM cloud (/odin1/cloud_slam, odom frame, x y z rgb) into a voxel-downsampled global map and
republish it, so rviz shows the growing map instead of only the current scan (rviz decay would keep every raw point
and run out of memory).

Each voxel keeps the first point that fell into it (position + color). Published at PUB_HZ on /odin1/map_accum.
Also publishes the trajectory from /odin1/odometry as nav_msgs/Path on /odin1/accum_path (Odin1's own /odin1/path is empty).
Usage: python3 odin1_map_accum.py [voxel_m=0.05] [pub_hz=1.0] [in_topic=/odin1/cloud_slam] [out_topic=/odin1/map_accum]
"""
import sys, time, numpy as np, rclpy, rclpy.executors
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

VOX = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
PUB_HZ = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
IN = sys.argv[3] if len(sys.argv) > 3 else '/odin1/cloud_slam'
OUT = sys.argv[4] if len(sys.argv) > 4 else '/odin1/map_accum'
NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
OUT_DT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<f4')])
FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'rgb'))]

rclpy.init(); n = rclpy.create_node('odin1_map_accum')
pub = n.create_publisher(PointCloud2, OUT, QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
keys = np.zeros(0, np.int64); pts = np.zeros(0, OUT_DT)   # global map (unique voxel keys, one point per voxel)
pend_k, pend_p = [], []                                     # scans waiting to be merged
frame_id = ['odom']; stats = {'scans': 0}


def vkey(x, y, z):
    i = np.floor(np.stack([x, y, z], 1) / VOX).astype(np.int64) + (1 << 20)   # +-52 km range at 5 cm
    return (i[:, 0] << 42) | (i[:, 1] << 21) | i[:, 2]


def on_cloud(m):
    dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields],
                   'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt)
    ok = np.isfinite(a['x']) & np.isfinite(a['y']) & np.isfinite(a['z'])
    a = a[ok]
    p = np.empty(len(a), OUT_DT); p['x'], p['y'], p['z'] = a['x'], a['y'], a['z']
    # keep the packed color bits unchanged (rgb may be FLOAT32 or UINT32 in the source; rviz reads it as float32 bits)
    p['rgb'] = np.ascontiguousarray(a['rgb']).view('<f4') if 'rgb' in a.dtype.names and a['rgb'].dtype.itemsize == 4 else 0
    k = vkey(p['x'], p['y'], p['z']); k, i = np.unique(k, return_index=True)
    pend_k.append(k); pend_p.append(p[i]); frame_id[0] = m.header.frame_id; stats['scans'] += 1


def merge_and_publish():
    global keys, pts
    if pend_k:
        nk = np.concatenate(pend_k); npnt = np.concatenate(pend_p); pend_k.clear(); pend_p.clear()
        allk = np.concatenate([keys, nk]); allp = np.concatenate([pts, npnt])
        keys, i = np.unique(allk, return_index=True)            # first occurrence = existing voxel wins
        pts = allp[i]
    msg = PointCloud2(height=1, width=len(pts), fields=FIELDS, is_bigendian=False, point_step=16,
                      row_step=16 * len(pts), is_dense=True, data=pts.tobytes())
    msg.header.frame_id = frame_id[0]; msg.header.stamp = n.get_clock().now().to_msg()
    pub.publish(msg)


path_pub = n.create_publisher(Path, '/odin1/accum_path', QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
path = Path(); last_pose = [None]


def on_odom(m):
    p = m.pose.pose.position
    if last_pose[0] is not None and (p.x - last_pose[0][0]) ** 2 + (p.y - last_pose[0][1]) ** 2 + (p.z - last_pose[0][2]) ** 2 < 0.02 ** 2:
        return                                   # keep a pose every 2 cm
    last_pose[0] = (p.x, p.y, p.z)
    path.header = m.header; path.poses.append(PoseStamped(header=m.header, pose=m.pose.pose))


n.create_subscription(Odometry, '/odin1/odometry', on_odom, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
n.create_timer(0.5, lambda: path_pub.publish(path) if path.poses else None)
n.create_subscription(PointCloud2, IN, on_cloud, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
n.create_timer(1.0 / PUB_HZ, merge_and_publish)
n.create_timer(10.0, lambda: print(f'map_accum: {stats["scans"]} scans, {len(pts)} voxels ({VOX * 100:.0f} cm)', flush=True))
print(f'odin1_map_accum: {IN} -> {OUT}, voxel {VOX} m, {PUB_HZ} Hz', flush=True)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
