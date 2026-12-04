"""Evaluate ss1_offline_ab.sh results: start/end still windows from the bag IMU, then per config the start-end drift
(position, height, rotation), smoothed path, LIO feature/residual timeline and when the drift built up.
usage: python3 ss1_repro_eval.py <bag_name>
"""
import sys, os, re, glob, sqlite3, numpy as np
from scipy.spatial.transform import Rotation as R
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

NAME = sys.argv[1]
BAG = os.path.expanduser(f'~/livo_ws/bags/{NAME}'); RUN = os.path.expanduser(f'~/livo_ws/runs/{NAME}')
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
c = sqlite3.connect(glob.glob(f'{BAG}/*.db3')[0])
tid = c.execute('select id from topics where name=?', ('/ss1/camera1/imu',)).fetchone()[0]
m = [deserialize_message(b, Imu) for (b,) in c.execute('select data from messages where topic_id=? order by timestamp', (tid,))]
ti = np.array([st(x.header) for x in m]); o = np.argsort(ti); ti = ti[o]
w = np.array([[x.angular_velocity.x, x.angular_velocity.y, x.angular_velocity.z] for x in m])[o]
a = np.array([[x.linear_acceleration.x, x.linear_acceleration.y, x.linear_acceleration.z] for x in m])[o]
n = np.linalg.norm(w - np.median(w[:200], 0), axis=1); k = int(0.3 / np.median(np.diff(ti)))
sm = np.convolve(n, np.ones(k) / k, 'same'); mv = np.where(sm > 0.05)[0]
S = (ti[0] + 0.3, ti[mv[0]] - 0.3); E = (ti[mv[-1]] + 0.3, ti[-1] - 0.3)
print(f'IMU: still at start {S[1] - S[0]:.1f} s, moving {E[0] - S[1]:.0f} s, still at end {E[1] - E[0]:.1f} s; '
      f'peak rotation {np.degrees(np.linalg.norm(w, axis=1).max()):.0f} deg/s, peak |a| {np.linalg.norm(a, axis=1).max():.1f} m/s^2')
gs = np.linalg.norm(a[(ti > S[0]) & (ti < S[1])].mean(0)); ge = np.linalg.norm(a[(ti > E[0]) & (ti < E[1])].mean(0)) if E[1] > E[0] else np.nan
print(f'     gravity magnitude still-start {gs:.3f}, still-end {ge:.3f} m/s^2')
t0 = ti[0]


def smooth(t, p, win=0.5):
    cs = np.cumsum(np.vstack([np.zeros(3), p]), 0); lo = np.searchsorted(t, t - win / 2); hi = np.searchsorted(t, t + win / 2)
    return (cs[hi] - cs[lo]) / (hi - lo)[:, None]


for v in sys.argv[2:] or ('onboard_cfg', 'pc_cfg', 's1_replay'):
    f = f'{RUN}/{v}/traj.txt'
    if not os.path.exists(f):
        print(v, 'missing'); continue
    d = np.loadtxt(f); d = d[np.unique(d[:, 0], return_index=True)[1]]; t, p, q = d[:, 0], d[:, 1:4], R.from_quat(d[:, 4:8])
    ms = (t >= S[0]) & (t <= S[1]); me = (t >= E[0]) & (t <= E[1])
    if ms.sum() < 3 or me.sum() < 3:
        print(v, 'not enough poses in still windows'); continue
    ps, pe = p[ms].mean(0), p[me].mean(0); qs, qe = q[ms].mean(), q[me].mean(); dd = pe - ps
    path = np.linalg.norm(np.diff(smooth(t, p), axis=0), axis=1).sum()
    print(f'\n== {v}: {len(t)} poses, smoothed path {path:.1f} m, max distance from start {np.linalg.norm(p - ps, axis=1).max():.1f} m, '
          f'max pose gap {np.diff(t).max() * 1e3:.0f} ms')
    print(f'   END - START: {np.linalg.norm(dd) * 100:.1f} cm ({np.linalg.norm(dd) / max(path, 1e-6) * 100:.2f}% of path), '
          f'world xyz [{dd[0] * 100:+.1f} {dd[1] * 100:+.1f} {dd[2] * 100:+.1f}] cm, rotation {np.degrees((qs.inv() * qe).magnitude()):.2f} deg')
    # when did the error build up: distance of the smoothed track from its final "end" value is not drift; instead track
    # position relative to start every 10 s
    print('   t(s) rel start, position [x y z] m:', '  '.join(f'{tt - t0:.0f}:[{x:+.2f} {y:+.2f} {z:+.2f}]' for tt, (x, y, z)
                                                         in zip(t[::max(1, len(t) // 10)], p[::max(1, len(t) // 10)] - ps)))
    s = open(f'{RUN}/{v}/fastlivo.log', errors='replace').read()
    eff = np.array([int(x) for x in re.findall(r'effective feature num: (\d+)', s)]); res = np.array([float(x) for x in re.findall(r'average residual: ([\d.]+)', s)])
    drop = (re.findall(r'dropped (\d+) old images', s) or ['0'])[-1]
    print(f'   LIO effective features median {np.median(eff):.0f}, p5 {np.percentile(eff, 5):.0f}, min {eff.min()}; '
          f'residual median {np.median(res) * 1000:.1f} p95 {np.percentile(res, 95) * 1000:.1f} mm; not synced {s.count("not synced")}; '
          f'images dropped {drop}')
