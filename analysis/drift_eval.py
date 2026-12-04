"""Cumulative drift from a closed-loop dual recording: the rig starts and ends at the same marked pose, holding still.

usage: python3 drift_eval.py <name>
  bags  ~/livo_ws/bags/<name>/{ss1,odin1}  (IMU -> still windows at start and end; /odin1/odometry = Odin1's own SLAM)
  runs  ~/livo_ws/runs/<name>/{ss1,odin1}/traj.txt   (from dual_offline.sh)
Per trajectory: mean pose in the start and end still windows -> translation drift |p_end - p_start| (cm, % of path)
and rotation drift (deg). Path length is measured on a 0.5 s moving average so pose jitter does not inflate it.
FAST-LIVO2 has no loop closure, so the start/end difference is the accumulated drift (plus how well the rig was put back).
"""
import sys, os, glob, sqlite3, numpy as np
from scipy.spatial.transform import Rotation as R
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

NAME = sys.argv[1]
BAG = os.path.expanduser(f'~/livo_ws/bags/{NAME}'); RUN = os.path.expanduser(f'~/livo_ws/runs/{NAME}')
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def rows(d, topic):
    c = sqlite3.connect(glob.glob(f'{d}/*.db3')[0])
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    yield from c.execute('select data from messages where topic_id=? order by timestamp', (tid,))


def still_windows(d, topic, thr=0.05):
    m = [deserialize_message(b, Imu) for (b,) in rows(d, topic)]
    t = np.array([st(x.header) for x in m]); w = np.array([[x.angular_velocity.x, x.angular_velocity.y, x.angular_velocity.z] for x in m])
    o = np.argsort(t); t, w = t[o], w[o]
    n = np.linalg.norm(w - np.median(w[:200], 0), axis=1)
    k = max(1, int(0.3 / np.median(np.diff(t)))); sm = np.convolve(n, np.ones(k) / k, 'same')
    moving = np.where(sm > thr)[0]
    return (t[0] + 0.3, t[moving[0]] - 0.3), (t[moving[-1]] + 0.3, t[-1] - 0.3)


def tum(p):
    d = np.loadtxt(p); d = d[np.unique(d[:, 0], return_index=True)[1]]
    return d[:, 0], d[:, 1:4], R.from_quat(d[:, 4:8])


def odin_own():
    om = [deserialize_message(b, Odometry) for (b,) in rows(f'{BAG}/odin1', '/odin1/odometry')]
    t = np.array([st(m.header) for m in om]); _, ui = np.unique(t, return_index=True); om = [om[i] for i in ui]
    return (t[ui], np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in om]),
            R.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in om]))


def smooth_path(t, p, win=0.5):
    c = np.cumsum(np.vstack([np.zeros(3), p]), 0)
    lo = np.searchsorted(t, t - win / 2); hi = np.searchsorted(t, t + win / 2)
    ps = (c[hi] - c[lo]) / (hi - lo)[:, None]
    return np.linalg.norm(np.diff(ps, axis=0), axis=1).sum()


W = {'ss1': still_windows(f'{BAG}/ss1', '/ss1/camera1/imu'), 'odin1': still_windows(f'{BAG}/odin1', '/odin1/imu')}
T = {'SS1 FAST-LIVO2': ('ss1', tum(f'{RUN}/ss1/traj.txt')), 'Odin1 FAST-LIVO2': ('odin1', tum(f'{RUN}/odin1/traj.txt')),
     'Odin1 own SLAM': ('odin1', odin_own())}
for dev, (s, e) in W.items():
    print(f'{dev}: still at start {s[1] - s[0]:.1f} s, at end {e[1] - e[0]:.1f} s, moving {e[0] - s[1]:.0f} s')
print(f'\n{"":18s} | {"path":>8s} | {"drift":>9s} | {"% of path":>9s} | {"rotation":>8s} | {"end jitter":>10s} | end - start (start frame)')
res = {}
for lab, (dev, (t, p, q)) in T.items():
    (s0, s1), (e0, e1) = W[dev]
    ms = (t >= s0) & (t <= s1); me = (t >= e0) & (t <= e1)
    if ms.sum() < 3 or me.sum() < 3:
        print(f'{lab:18s} | not enough poses in the still windows ({ms.sum()}, {me.sum()})'); continue
    ps, pe = p[ms].mean(0), p[me].mean(0); qs, qe = q[ms].mean(), q[me].mean()
    d = pe - ps; path = smooth_path(t[(t >= s0) & (t <= e1)], p[(t >= s0) & (t <= e1)])
    rot = np.degrees((qs.inv() * qe).magnitude()); dl = qs.inv().apply(d)     # displacement in the start body frame
    jit = np.linalg.norm(p[me].std(0)) * 1000
    res[lab] = (np.linalg.norm(d), path, rot, dl)
    print(f'{lab:18s} | {path:6.2f} m | {np.linalg.norm(d) * 100:6.1f} cm | {np.linalg.norm(d) / path * 100:8.2f}% | {rot:6.2f}° | '
          f'{jit:7.1f} mm | [{dl[0] * 100:+.1f} {dl[1] * 100:+.1f} {dl[2] * 100:+.1f}] cm')
print('\n"end - start" is expressed in each device\'s own start frame (axes differ between devices); the rig was put back '
      'by hand, so a common placement error of ~1 cm adds to every row.')
