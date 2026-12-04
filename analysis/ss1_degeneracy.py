"""Geometric degeneracy of SS1 scans over a recording: how well does each scan constrain translation, and along which
world direction is it weakest?  For point-to-plane registration the translational information is H = sum n n^T over
planar points (n = local surface normal). Small eigenvalue -> the scan can slide along that eigenvector.
Directions are rotated into the FAST-LIVO2 world frame with the given trajectory (TUM), so they can be compared with
the drift direction.
usage: python3 ss1_degeneracy.py <bag_name> <traj.txt> [every_nth_scan=5]
"""
import sys, os, glob, sqlite3, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R, Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

NAME, TRAJ = sys.argv[1], sys.argv[2]; EVERY = int(sys.argv[3]) if len(sys.argv) > 3 else 5
BAG = os.path.expanduser(f'~/livo_ws/bags/{NAME}')
NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
d = np.loadtxt(TRAJ); d = d[np.unique(d[:, 0], return_index=True)[1]]
slerp = Slerp(d[:, 0], R.from_quat(d[:, 4:8]))
c = sqlite3.connect(glob.glob(f'{BAG}/*.db3')[0])
tid = c.execute('select id from topics where name=?', ('/ss1/camera1/lidar/point_cloud',)).fetchone()[0]
rows = []; t_first = None
for i, (b,) in enumerate(c.execute('select data from messages where topic_id=? order by timestamp', (tid,))):
    if i % EVERY:
        continue
    m = deserialize_message(b, PointCloud2)
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; t_first = t_first or t
    if t < d[0, 0] or t > d[-1, 0]:
        continue
    dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields],
                   'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt); p = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)
    r = np.linalg.norm(p, axis=1); p = p[(r > 0.3) & (r < 20)]
    _, keep = np.unique(np.floor(p / 0.1).astype(np.int64), axis=0, return_index=True); p = p[keep]
    if len(p) < 200:
        rows.append((t - t_first, 0, 0, np.nan, np.nan, np.nan, 0)); continue
    tree = cKDTree(p); dist, nn = tree.query(p, 10)
    X = p[nn] - p[nn].mean(1, keepdims=True); ev, V = np.linalg.eigh(np.einsum('nki,nkj->nij', X, X))
    ok = (ev[:, 0] < 0.1 * ev[:, 1]) & (dist[:, -1] < 0.5)
    n = V[ok][:, :, 0]
    H = n.T @ n / max(len(n), 1)                     # translational information per planar point (normalized)
    w, U = np.linalg.eigh(H)
    weak_w = slerp([t]).apply(U[:, 0])[0]           # weakest direction in the world frame
    rows.append((t - t_first, len(n), w[0], *weak_w, w[2]))
rows = np.array(rows)
t, npl, wmin = rows[:, 0], rows[:, 1], rows[:, 2]; dirs = rows[:, 3:6]
print(f'{len(rows)} scans analysed. weakest-direction eigenvalue (0 = fully degenerate, 0.33 = isotropic): '
      f'median {np.nanmedian(wmin):.3f}, p5 {np.nanpercentile(wmin, 5):.3f}')
print(' t(s)    planar  w_min  weakest dir in world [x y z]   |x-component|')
for lo in range(0, int(t.max()) + 1, 30):
    mm = (t >= lo) & (t < lo + 30) & np.isfinite(dirs[:, 0])
    if not mm.any():
        continue
    # average the weakest direction (sign-free) via the dominant eigenvector of sum d d^T
    S = dirs[mm].T @ dirs[mm]; _, E = np.linalg.eigh(S); dm = E[:, -1] * np.sign(E[np.argmax(np.abs(E[:, -1])), -1])
    print(f'{lo:3d}-{lo + 30:3d}  {np.median(npl[mm]):6.0f}  {np.median(wmin[mm]):.3f}  [{dm[0]:+.2f} {dm[1]:+.2f} {dm[2]:+.2f}]'
          f'   {np.median(np.abs(dirs[mm, 0])):.2f}   (w_min < 0.02 in {np.mean(wmin[mm] < 0.02) * 100:.0f}% of scans)')
