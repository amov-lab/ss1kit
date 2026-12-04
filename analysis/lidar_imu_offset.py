"""LiDAR <-> IMU time offset (and rotation extrinsic check) from a hand-held rotation recording. SS1 or Odin1 bag.

Lidar angular velocity: point-to-plane ICP between consecutive scans (no de-skew); each scan is time-stamped with the
MEAN per-point time (the midpoint of first/last point is biased when points are not uniform in time).
Then w_imu(t + dt) ~ R_LI w_imu  vs  w_lidar(t): least squares over dt (1 ms grid, refined to 0.25 ms), bootstrap CI,
and a Kabsch fit of the rotation between the two angular-velocity sets (vs the configured extrinsic).

Convention: dt > 0  <=>  an event stamped t in the lidar appears at IMU stamp t + dt  (IMU stamps late)
            -> FAST-LIVO2:  imu_time_offset = dt   (IMU stamps are corrected as stamp - imu_time_offset)
usage: source /opt/ros/humble/setup.bash; python3 lidar_imu_offset.py <bag_dir> ss1|odin1
"""
import sys, glob, sqlite3, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu

BAG, DEV = sys.argv[1], sys.argv[2]
CFG = {'ss1': dict(cloud='/ss1/camera1/lidar/point_cloud', imu='/ss1/camera1/imu', R_IL=np.eye(3)),
       'odin1': dict(cloud='/odin1/cloud_raw', imu='/odin1/imu', R_IL=np.eye(3))}[DEV]   # R_IL: lidar -> IMU (FAST-LIVO2 extrinsic_R)
NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def rows(topic):
    c = sqlite3.connect(glob.glob(f'{BAG}/*.db3')[0])
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    yield from c.execute('select data from messages where topic_id=? order by timestamp', (tid,))


ims = [deserialize_message(b, Imu) for (b,) in rows(CFG['imu'])]
imu = np.array([[st(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in ims])
imu = imu[np.argsort(imu[:, 0])]
w_at = lambda t: np.stack([np.interp(t, imu[:, 0], imu[:, k]) for k in (1, 2, 3)], 1)


def load(m):
    dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields],
                   'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt); t0 = st(m.header)
    x = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)
    ok = np.isfinite(x).all(1) & (np.linalg.norm(x, axis=1) > 0.3) & (np.linalg.norm(x, axis=1) < 8)
    if DEV == 'odin1':
        ok &= a['confidence'] >= 35; tp = t0 + a['offset_time'].astype(np.float64)
    else:
        tp = a['timestamp'] * 1e-6
    return x[ok], tp[ok].mean()


def down(x, v=0.08):
    _, idx = np.unique(np.floor(x / v).astype(np.int64), axis=0, return_index=True)
    return x[idx]


def normals(x, tree, k=10):
    _, nn = tree.query(x, k); P = x[nn] - x[nn].mean(1, keepdims=True)
    w, V = np.linalg.eigh(np.einsum('nki,nkj->nij', P, P))
    return V[:, :, 0], w[:, 0] / (w.sum(1) + 1e-12)


def icp(src, dst, tree, nrm, flat):
    T = np.eye(4)
    for _ in range(20):
        s = src @ T[:3, :3].T + T[:3, 3]
        d, j = tree.query(s, 1, distance_upper_bound=0.3)
        ok = np.isfinite(d) & (flat[np.minimum(j, len(flat) - 1)] < 0.02)
        if ok.sum() < 100:
            return None
        p, q, n = s[ok], dst[j[ok]], nrm[j[ok]]
        x = np.linalg.lstsq(np.hstack([np.cross(p, n), n]), ((q - p) * n).sum(1), rcond=None)[0]
        dT = np.eye(4); dT[:3, :3] = Rot.from_rotvec(x[:3]).as_matrix(); dT[:3, 3] = x[3:]; T = dT @ T
        if np.linalg.norm(x) < 1e-6:
            break
    return T


tl = []; prev = None
for (b,) in rows(CFG['cloud']):
    x, tm = load(deserialize_message(b, PointCloud2)); x = down(x)
    if prev is not None and len(x) > 300:
        tree = cKDTree(prev[1]); nrm, flat = normals(prev[1], tree)
        T = icp(x, prev[1], tree, nrm, flat)                   # p_{k-1} = T p_k
        if T is not None:
            tl.append([0.5 * (tm + prev[0]), *(Rot.from_matrix(T[:3, :3]).as_rotvec() / (tm - prev[0]))])
    prev = (tm, x)
tl = np.array(tl)
t_s, w_s = tl[:, 0], tl[:, 1:4]
# use only frames with real rotation and not too fast (ICP without de-skew degrades above ~2 rad/s)
wn = np.linalg.norm(w_at(t_s), axis=1); use = (wn > 0.2) & (wn < 2.0) & np.isfinite(w_s).all(1)
t_s, w_s = t_s[use], w_s[use]
R_LI = CFG['R_IL'].T
grid = np.arange(-0.10, 0.10 + 1e-9, 0.00025)
E = np.stack([np.linalg.norm(w_at(t_s + g) @ R_LI.T - w_s, axis=1) for g in grid])   # [dt, sample]
cost = np.median(E, 1); k = int(np.argmin(cost)); dt = grid[k]
rng = np.random.default_rng(0)
boot = np.array([grid[np.argmin(np.median(E[:, rng.integers(0, E.shape[1], E.shape[1])], 1))] for _ in range(300)])
# rotation check at best dt
wi = w_at(t_s + dt); U, _, Vt = np.linalg.svd(w_s.T @ wi)
R_fit = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt         # w_s ~ R_fit w_i
dR = Rot.from_matrix(R_fit @ R_LI.T)
# |w| cross-correlation as an independent estimate (frame independent)
a = np.linalg.norm(w_s, axis=1); a = a - a.mean()
ncc = [np.dot(a, (lambda b: b - b.mean())(np.linalg.norm(w_at(t_s + g), axis=1))) for g in grid]
scale = np.median(np.linalg.norm(w_s, axis=1)) / np.median(np.linalg.norm(wi, axis=1))
print(f'{DEV}: {len(tl)} scan pairs, {len(t_s)} used (0.2 < |w| < 2 rad/s)')
print(f'  IMU time offset (lsq)   : {dt * 1e3:+.2f} ms   95% CI [{np.percentile(boot, 2.5) * 1e3:+.2f}, {np.percentile(boot, 97.5) * 1e3:+.2f}] ms')
print(f'  IMU time offset (|w| ncc): {grid[int(np.argmax(ncc))] * 1e3:+.2f} ms')
print(f'  residual at best / at 0 : {cost[k]:.4f} / {cost[np.argmin(np.abs(grid))]:.4f} rad/s')
print(f'  rotation lidar<->IMU vs configured extrinsic: {np.degrees(dR.magnitude()):.2f} deg  (rotvec deg {np.degrees(dR.as_rotvec()).round(2)})')
print(f'  rate scale lidar/IMU    : {scale:.3f}')
print(f'  -> FAST-LIVO2 imu_time_offset = {dt:.4f}')
