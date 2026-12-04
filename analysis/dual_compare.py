"""Compare FAST-LIVO2 results of SS1 vs Odin1 from one rigid dual recording (dual_record.sh + dual_offline.sh).

usage: python3 dual_compare.py <name>
  bags  ~/livo_ws/bags/<name>/{ss1,odin1}        (IMU for clock alignment, Odin1's own /odin1/odometry as reference)
  runs  ~/livo_ws/runs/<name>/{ss1,odin1}/traj.txt, all_raw_points.pcd, all_downsampled_points.pcd
What it reports
  * clock offset SS1 -> Odin1 (cross-correlating |gyro|, frame independent) and rig rotation IMU_ss1 -> IMU_odin1
  * per device: duration, path, loop error |end - start| (you returned to the start pose)
  * trajectory consistency SS1 vs Odin1 (time-aligned, SE3-aligned): ATE, relative pose error over 1 s
  * Odin1's own SLAM odometry vs both
  * maps: points, occupied 5 cm voxels, colored fraction, plane thickness (local PCA on the raw map)
"""
import sys, os, sqlite3, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R, Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

NAME = sys.argv[1]
BAG = os.path.expanduser(f'~/livo_ws/bags/{NAME}'); RUN = os.path.expanduser(f'~/livo_ws/runs/{NAME}')


def bag_msgs(d, topic, T):
    db = [f for f in os.listdir(d) if f.endswith('.db3')][0]
    c = sqlite3.connect(os.path.join(d, db))
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    return [deserialize_message(b, T) for (b,) in c.execute('select data from messages where topic_id=? order by timestamp', (tid,))]


st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def gyro(d, topic):
    m = bag_msgs(d, topic, Imu)
    return np.array([st(x.header) for x in m]), np.array([[x.angular_velocity.x, x.angular_velocity.y, x.angular_velocity.z] for x in m])


# ---------------- clock offset + rig rotation from the two IMUs ----------------
ts, ws = gyro(f'{BAG}/ss1', '/ss1/camera1/imu')
to, wo = gyro(f'{BAG}/odin1', '/odin1/imu')
dt = 0.005
g = lambda t, w, grid: np.interp(grid, t, np.linalg.norm(w, axis=1))
gs = np.arange(ts[0], ts[-1], dt); go = np.arange(to[0], to[-1], dt)
a = g(ts, ws, gs); b = g(to, wo, go)
a -= a.mean(); b -= b.mean()
xc = np.correlate(b, a, 'full'); k = np.argmax(xc) - (len(a) - 1)
off0 = go[0] - gs[0] + k * dt     # t_odin = t_ss1 + off
# refine to sub-sample on a +-20 ms window
cands = off0 + np.arange(-0.02, 0.02, 0.0005)
grid = np.arange(max(ts[0], to[0] - off0) + 1, min(ts[-1], to[-1] - off0) - 1, dt)
sc = [np.corrcoef(g(ts, ws, grid), g(to, wo, grid + o))[0, 1] for o in cands]
OFF = cands[int(np.argmax(sc))]
wo_on_s = np.stack([np.interp(ts, to - OFF, wo[:, i]) for i in range(3)], 1)
mask = (ts > to[0] - OFF) & (ts < to[-1] - OFF) & (np.linalg.norm(ws, axis=1) > 0.3)
H = ws[mask].T @ wo_on_s[mask]; U, S, Vt = np.linalg.svd(H)
Rrig = (Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T)   # w_odin = Rrig @ w_ss1
res = np.linalg.norm(wo_on_s[mask] - ws[mask] @ Rrig.T, axis=1)
print(f'clock: t_odin1 = t_ss1 + {OFF:.4f} s  (|gyro| corr {max(sc):.4f}),  rig rotation IMU_ss1->IMU_odin1 '
      f'rotvec(deg) {np.degrees(R.from_matrix(Rrig).as_rotvec()).round(1)}, gyro residual median {np.median(res):.3f} rad/s')


# ---------------- trajectories ----------------
def tum(p):
    d = np.loadtxt(p); d = d[np.unique(d[:, 0], return_index=True)[1]]   # Slerp needs strictly increasing stamps
    return d[:, 0], d[:, 1:4], R.from_quat(d[:, 4:8])


def summary(name, t, p):
    path = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    gap = np.diff(t).max()
    print(f'{name:14s} {len(t):5d} poses {t[-1] - t[0]:6.1f} s  path {path:6.2f} m  loop error |end-start| '
          f'{np.linalg.norm(p[-1] - p[0]) * 100:6.1f} cm ({np.linalg.norm(p[-1] - p[0]) / path * 100:.2f}% of path)  max gap {gap * 1e3:.0f} ms')


T = {}
t, p, q = tum(f'{RUN}/ss1/traj.txt'); T['ss1'] = (t + OFF, p, q)           # into Odin1 clock
T['odin1'] = tum(f'{RUN}/odin1/traj.txt')
om = bag_msgs(f'{BAG}/odin1', '/odin1/odometry', Odometry)
_, ui = np.unique([st(m.header) for m in om], return_index=True); om = [om[i] for i in ui]
T['odin1_own'] = (np.array([st(m.header) for m in om]),
                  np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in om]),
                  R.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in om]))
print()
for k, (t, p, q) in T.items():
    summary({'ss1': 'SS1 FAST-LIVO2', 'odin1': 'Odin1 FAST-LIVO2', 'odin1_own': 'Odin1 own SLAM'}[k], t, p)


def interp(tq, t, p, q):
    m = (tq >= t[0]) & (tq <= t[-1])
    return m, np.stack([np.interp(tq[m], t, p[:, i]) for i in range(3)], 1), Slerp(t, q)(tq[m])


def umeyama(A, B):  # B ~ R A + t
    ma, mb = A.mean(0), B.mean(0); Hm = (A - ma).T @ (B - mb); U, S, Vt = np.linalg.svd(Hm)
    Rm = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return Rm, mb - Rm @ ma


def compare(na, nb):
    ta, pa, qa = T[na]; tb, pb, qb = T[nb]
    m, pbi, qbi = interp(ta, tb, pb, qb)
    A, Bq = pa[m], qbi
    Rm, tm = umeyama(A, pbi)
    e = np.linalg.norm(A @ Rm.T + tm - pbi, axis=1)
    # relative pose error over 1 s: compare motion magnitudes (frame-independent)
    tt = ta[m]; j = np.searchsorted(tt, tt + 1.0); ok = j < len(tt); i0 = np.where(ok)[0]; i1 = j[ok]
    da = np.linalg.norm(A[i1] - A[i0], axis=1); db = np.linalg.norm(pbi[i1] - pbi[i0], axis=1)
    ra = (qa[m][i0].inv() * qa[m][i1]).magnitude(); rb = (Bq[i0].inv() * Bq[i1]).magnitude()
    print(f'{na:>9s} vs {nb:<9s} {m.sum():5d} matched  ATE rmse {np.sqrt((e ** 2).mean()) * 100:5.1f} cm  max {e.max() * 100:5.1f} cm   '
          f'1 s RPE: translation {np.sqrt(((da - db) ** 2).mean()) * 100:4.1f} cm  rotation {np.degrees(np.sqrt(((ra - rb) ** 2).mean())):4.2f} deg')
    return e


print('\nconsistency (time aligned by the IMU clock offset, SE3 aligned; the two IMUs sit a few cm apart, so a few cm is expected):')
compare('ss1', 'odin1'); compare('odin1', 'odin1_own'); compare('ss1', 'odin1_own')


# ---------------- maps ----------------
def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = b''
        while not hdr.endswith(b'DATA binary\n'):
            hdr += f.read(1)
        n = int([l for l in hdr.split(b'\n') if l.startswith(b'POINTS')][0].split()[1])
        a = np.frombuffer(f.read(n * 16), np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')]))
    return np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64), a['rgb']


def thickness(xyz, rng, nq=20000, r=0.15, minpts=40):
    sub = xyz[rng.choice(len(xyz), min(len(xyz), 3_000_000), replace=False)]
    tree = cKDTree(sub); qi = rng.choice(len(sub), nq, replace=False); th = []
    for nb in tree.query_ball_point(sub[qi], r):
        if len(nb) < minpts:
            continue
        P = sub[nb]; ev = np.linalg.eigvalsh(np.cov((P - P.mean(0)).T))   # ascending
        if ev[1] > 0.25 * ev[2] and ev[0] < 0.05 * ev[1]:                    # 2-D spread, flat -> a plane patch
            th.append(np.sqrt(ev[0]))
    th = np.array(th)
    return len(th), np.median(th), np.percentile(th, 90)


print('\nmaps:')
rng = np.random.default_rng(0)
for dev in ('ss1', 'odin1'):
    raw, rgb = read_pcd(f'{RUN}/{dev}/all_raw_points.pcd')
    ds, _ = read_pcd(f'{RUN}/{dev}/all_downsampled_points.pcd')
    ext = np.percentile(ds, 99, axis=0) - np.percentile(ds, 1, axis=0)
    npl, med, p90 = thickness(raw, rng)
    print(f'{dev:6s} raw {len(raw) / 1e6:6.2f} M pts, 5 cm voxels {len(ds) / 1e3:6.0f} k (~{len(ds) * 0.05 ** 2:.0f} m^2 of surface), '
          f'extent {ext.round(1)} m, colored {np.mean((rgb & 0xFFFFFF) != 0) * 100:.0f}%   plane thickness (1 sigma) median {med * 1000:.1f} mm, '
          f'p90 {p90 * 1000:.1f} mm  ({npl} plane patches)')
