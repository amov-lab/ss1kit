#!/bin/bash
# Verify the Odin1 IMU time offset: FAST-LIVO2 offline on the Odin1 bag with several imu_time_offset values,
# then score each trajectory against the SS1 trajectory and Odin1's own SLAM (same recording).
# usage: ./odin1_offset_sweep.sh <name> [offsets...]      (default: 0.0 0.008 0.016 0.020 0.025; write floats, e.g. 0.0 -
#        an integer 0 makes FAST-LIVO2 abort with InvalidParameterTypeException). Finished offsets are skipped.
NAME=$1; shift; OFFS=${@:-0.0 0.008 0.016 0.020 0.025}
WS=$HOME/livo_ws; BAG=$WS/bags/$NAME; OUT=$WS/runs/$NAME/odin1_sweep; LOG=$WS/src/fast_livo2/Log
set +u; source $WS/env.sh; set -u
unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=77
mkdir -p $OUT; cd $WS
for o in $OFFS; do
  [ -f $OUT/traj_off$o.txt ] && { echo "== $o: already done"; continue; }
  P=$OUT/odin1_off$o.yaml
  sed -E "s/^( *imu_time_offset:).*/\1 $o/" install/fast_livo/share/fast_livo/config/odin1.yaml > $P
  sed -i -E "s/^( *pcd_save_en:).*/\1 false/" $P
  grep -q "imu_time_offset: $o" $P || { echo "failed to set offset in $P"; exit 1; }
  rm -f $LOG/result/odin1.txt
  echo "== imu_time_offset $o  $(date +%H:%M:%S)"
  ros2 launch fast_livo mapping_odin1.launch.py use_rviz:=False decompress:=True params_file:=$P > $OUT/off$o.log 2>&1 & LP=$!
  sleep 8
  ros2 bag play $BAG/odin1 --topics /odin1/cloud_raw /odin1/imu /odin1/image/compressed > /dev/null 2>&1
  sleep 5; pkill -INT -f '[f]astlivo_mapping'; sleep 6; kill -INT $LP 2>/dev/null; sleep 2
  pkill -9 -f '[f]astlivo_mapping'; pkill -f '[s]s1_decompress'; wait $LP 2>/dev/null
  cp $LOG/result/odin1.txt $OUT/traj_off$o.txt
done
python3 - $WS/runs/$NAME $BAG $OFFS <<'EOF'
import sys, glob, sqlite3, numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
run, bag, offs = sys.argv[1], sys.argv[2], sys.argv[3:]
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
def rows(d, topic):
    c = sqlite3.connect(glob.glob(f'{d}/*.db3')[0]); tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    yield from c.execute('select data from messages where topic_id=? order by timestamp', (tid,))
def gy(d, topic):
    m = [deserialize_message(b, Imu) for (b,) in rows(d, topic)]
    return np.array([st(x.header) for x in m]), np.linalg.norm([[x.angular_velocity.x, x.angular_velocity.y, x.angular_velocity.z] for x in m], axis=1)
ts, a = gy(f'{bag}/ss1', '/ss1/camera1/imu'); to, b = gy(f'{bag}/odin1', '/odin1/imu')
dt = 0.005; gs = np.arange(ts[0], ts[-1], dt); go = np.arange(to[0], to[-1], dt)
A = np.interp(gs, ts, a); B = np.interp(go, to, b); A -= A.mean(); B -= B.mean()
k = np.argmax(np.correlate(B, A, 'full')) - (len(A) - 1); OFF = go[0] - gs[0] + k * dt   # coarse is enough for ATE
def tum(p):
    d = np.loadtxt(p); d = d[np.unique(d[:, 0], return_index=True)[1]]; return d[:, 0], d[:, 1:4], R.from_quat(d[:, 4:8])
t, p, q = tum(f'{run}/ss1/traj.txt'); refs = {'SS1': (t + OFF, p, q)}
om = [deserialize_message(b, Odometry) for (b,) in rows(f'{bag}/odin1', '/odin1/odometry')]
tt, ui = np.unique([st(m.header) for m in om], return_index=True); om = [om[i] for i in ui]
refs['Odin1 own'] = (tt, np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in om]),
                     R.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in om]))
def score(test, ref):
    ta, pa, qa = test; tb, pb, qb = ref
    m = (ta >= tb[0]) & (ta <= tb[-1]); tq = ta[m]
    pbi = np.stack([np.interp(tq, tb, pb[:, i]) for i in range(3)], 1); qbi = Slerp(tb, qb)(tq); A = pa[m]
    ma, mb = A.mean(0), pbi.mean(0); U, S, Vt = np.linalg.svd((A - ma).T @ (pbi - mb))
    Rm = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    e = np.linalg.norm((A - ma) @ Rm.T + mb - pbi, axis=1)
    j = np.searchsorted(tq, tq + 0.5); ok = j < len(tq); i0 = np.where(ok)[0]; i1 = j[ok]
    ra = (qa[m][i0].inv() * qa[m][i1]).magnitude(); rb = (qbi[i0].inv() * qbi[i1]).magnitude()
    return np.sqrt((e ** 2).mean()) * 100, np.degrees(np.sqrt(((ra - rb) ** 2).mean()))
def jit(T, win=0.5):
    t, p = T[0], T[1]; c = np.cumsum(np.vstack([np.zeros(3), p]), 0)
    lo = np.searchsorted(t, t - win / 2); hi = np.searchsorted(t, t + win / 2)
    ma = (c[hi] - c[lo]) / (hi - lo)[:, None]
    return np.sqrt((np.linalg.norm(p - ma, axis=1) ** 2).mean()) * 1000
print(f'\n{"imu_time_offset":>16s} | {"ATE vs SS1":>10s} {"RPE rot":>8s} | {"ATE vs Odin1 own":>16s} {"RPE rot":>8s} | {"path":>7s} | jitter')
for o in offs:
    try:
        T = tum(f'{run}/odin1_sweep/traj_off{o}.txt')
    except Exception as ex:
        print(f'{o:>16s} | failed: {ex}'); continue
    s1 = score(T, refs['SS1']); s2 = score(T, refs['Odin1 own'])
    print(f'{float(o) * 1e3:13.0f} ms | {s1[0]:7.2f} cm {s1[1]:6.3f}° | {s2[0]:13.2f} cm {s2[1]:6.3f}° | {np.linalg.norm(np.diff(T[1], axis=0), axis=1).sum():5.2f} m | {jit(T):.2f} mm')
print('(RPE rot = rotation error of 0.5 s relative motion vs the reference; jitter = RMS of position minus its 0.5 s moving average;\n lower is better for all. SS1 run used imu_time_offset 0.012.)')
EOF
