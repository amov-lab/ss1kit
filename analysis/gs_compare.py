#!/usr/bin/env python3
"""3DGS source-data comparison: SS1 + FAST-LIVO2, Odin1 + FAST-LIVO2, Odin1 built-in (closed-source) algorithm.

3DGS needs (1) images, (2) a camera pose for every image, (3) an initial (colored) point cloud in the same frame.
Sources (2026-12-02):
  SS1   bag ~/livo_ws/bags/raw_1202_184320    FAST-LIVO2 live ~/livo_ws/runs/pclive_1202_184320, offline raw_1202_184320/offline
  Odin1 bag ~/livo_ws/bags/odin_live_1202_185741  FAST-LIVO2 live ~/livo_ws/runs/odinlive_1202_185447, offline .../offline
        built-in: /odin1/odometry (10 Hz) + /odin1/odometry_highfreq (400 Hz), map = all /odin1/cloud_slam frames (odom, rgb)
Images: every frame decoded at half resolution (cv2 reduced decode). Sharpness = variance of the Laplacian (central
half of the image). Motion blur ratio = median sharpness while rotating > 1 rad/s / while < 0.2 rad/s (same recording,
so scene effects mostly cancel). Exposure: mean gray level, |change| between consecutive frames, saturated / black pixels.
White balance: frame-to-frame change of the mean R/G and B/G ratios (mid-tone pixels).
Poses: rate, high-frequency position jitter (vs 0.5 s moving mean), rotation jitter (angle to the slerp of the poses
+-0.2 s), path, ATE between sources (rigid alignment, position interpolated at common stamps).
Maps: points, colored fraction, 5 cm voxel coverage, points per voxel, plane thickness (map_compare method),
color consistency = median over 2 cm voxels (>= 8 points) of the per-voxel gray-level std (lower = better registered
and better colored: the same surface gets the same color from all views).
usage: python3 gs_compare.py      (prints a table, saves ~/livo_ws/runs/gs_compare.txt and .json)
"""
import os, glob, sqlite3, json, re, numpy as np, cv2
from scipy.spatial.transform import Rotation as R, Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Imu, PointCloud2, CameraInfo
from nav_msgs.msg import Odometry
import importlib.util
H = os.path.expanduser('~')
spec = importlib.util.spec_from_file_location('mc', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'map_compare_lib.py')); mc = importlib.util.module_from_spec(spec); spec.loader.exec_module(mc)
NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
BAG = {'ss1': f'{H}/livo_ws/bags/raw_1202_184320', 'odin1': f'{H}/livo_ws/bags/odin_live_1202_185741'}
TOP = {'ss1': dict(img='/ss1/camera1/color/image_raw/compressed', imu='/ss1/camera1/imu'),
       'odin1': dict(img='/odin1/image/compressed', imu='/odin1/imu')}
SRC = {  # label: (device, traj file or None, map dir or None)
    'SS1+FL2 实时': ('ss1', f'{H}/livo_ws/runs/pclive_1202_184320/traj.txt', f'{H}/livo_ws/runs/pclive_1202_184320'),
    'SS1+FL2 离线': ('ss1', f'{H}/livo_ws/runs/raw_1202_184320/offline/traj.txt', f'{H}/livo_ws/runs/raw_1202_184320/offline'),
    'Odin1+FL2 实时': ('odin1', f'{H}/livo_ws/runs/odinlive_1202_185447/traj.txt', f'{H}/livo_ws/runs/odinlive_1202_185447'),
    'Odin1+FL2 离线': ('odin1', f'{H}/livo_ws/runs/odinlive_1202_185447/offline/traj.txt', f'{H}/livo_ws/runs/odinlive_1202_185447/offline'),
    'Odin1 自带算法': ('odin1', None, None),
}


def rows(dev, topic):
    c = sqlite3.connect(glob.glob(f'{BAG[dev]}/*.db3')[0])
    yield from c.execute('select m.data from messages m join topics t on m.topic_id=t.id where t.name=? order by m.timestamp', (topic,))


st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


# ---------------------------------------------------------------- images
def images(dev):
    imu = [deserialize_message(b, Imu) for (b,) in rows(dev, TOP[dev]['imu'])]
    ti = np.array([st(m.header) for m in imu]); w = np.linalg.norm([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imu], axis=1)
    t, sharp, bright, sat, dark, rg, bg, kb, wr = [], [], [], [], [], [], [], [], []
    for (b,) in rows(dev, TOP[dev]['img']):
        m = deserialize_message(b, CompressedImage); kb.append(len(m.data) / 1e3)
        im = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if im is None: continue
        t.append(st(m.header)); g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        h, wd = g.shape; c = g[h // 4:3 * h // 4, wd // 4:3 * wd // 4]
        sharp.append(cv2.Laplacian(c, cv2.CV_64F).var()); bright.append(g.mean())
        sat.append((g >= 250).mean() * 100); dark.append((g <= 5).mean() * 100)
        mid = (g > 40) & (g < 215); bb, gg, rr = [im[..., i][mid].astype(np.float64).mean() for i in range(3)]
        rg.append(rr / gg); bg.append(bb / gg); wr.append(np.interp(t[-1], ti, w))
    t, sharp, bright, rg, bg, wr = map(np.array, (t, sharp, bright, rg, bg, wr))
    dt = np.diff(t); fast, still = wr > 1.0, wr < 0.2
    shape = cv2.imdecode(np.frombuffer(bytes(deserialize_message(next(rows(dev, TOP[dev]['img']))[0], CompressedImage).data), np.uint8), cv2.IMREAD_COLOR).shape
    return dict(n=len(t), rate=1 / np.median(dt), res=f'{shape[1]}x{shape[0]}', kb=np.median(kb), t=t,
                sharp=np.median(sharp), sharp_p10=np.percentile(sharp, 10),
                blur_ratio=np.median(sharp[fast]) / np.median(sharp[still]) if fast.sum() > 5 and still.sum() > 5 else np.nan,
                n_fast=int(fast.sum()), blurred=np.mean(sharp < 0.5 * np.percentile(sharp, 90)) * 100,
                bright=np.median(bright), dbright_p95=np.percentile(np.abs(np.diff(bright)), 95), dbright_max=np.abs(np.diff(bright)).max(),
                sat=np.median(sat), sat_p95=np.percentile(sat, 95), dark=np.median(dark),
                wb_p95=np.percentile(np.abs(np.diff(rg)) + np.abs(np.diff(bg)), 95), drops=int(np.sum(np.round(dt * (1 / np.median(dt))) - 1)))


# ---------------------------------------------------------------- poses
def tum(path):
    d = np.loadtxt(path); d = d[np.unique(d[:, 0], return_index=True)[1]]; return d[:, 0], d[:, 1:4], R.from_quat(d[:, 4:8])


def odom(dev, topic):
    ms = [deserialize_message(b, Odometry) for (b,) in rows(dev, topic)]
    t = np.array([st(m.header) for m in ms]); u = np.unique(t, return_index=True)[1]
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in ms])[u]
    q = R.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in ms])[u]
    return t[u], p, q


def pose_stats(T, img_t):
    t, p, q = T
    k = max(1, int(round(0.2 / np.median(np.diff(t)))))
    qa, qb = q[:-2 * k], q[2 * k:]                       # poses -0.2 s / +0.2 s around each pose
    mid = qa * R.from_rotvec(0.5 * (qa.inv() * qb).as_rotvec())   # rotational midpoint (slerp 0.5)
    rj = np.degrees((q[k:-k].inv() * mid).magnitude())
    c = np.cumsum(np.vstack([np.zeros(3), p]), 0); lo = np.searchsorted(t, t - 0.25); hi = np.searchsorted(t, t + 0.25); ps = (c[hi] - c[lo]) / (hi - lo)[:, None]
    v = np.r_[0, np.linalg.norm(np.diff(ps, axis=0), axis=1) / np.diff(t)]; mv = np.where(v > 0.05)[0]
    i0 = max(mv[0], 3); still = len(p) - mv[-1] > 5; i1 = mv[-1] + 1 if still else len(p) - 1
    e = (p[i1:].mean(0) if still else p[-1]) - p[:i0].mean(0)
    rot = np.degrees((q[i0 // 2].inv() * q[min(i1 + (len(p) - i1) // 2, len(p) - 1)]).magnitude())
    j = np.clip(np.searchsorted(t, img_t), 1, len(t) - 1); near = np.minimum(np.abs(t[j] - img_t), np.abs(t[j - 1] - img_t)) * 1e3
    inside = (img_t >= t[0]) & (img_t <= t[-1])
    return dict(rate=1 / np.median(np.diff(t)), n=len(t), jit=mc.jitter(t, p), rjit=np.sqrt((rj ** 2).mean()),
                path=np.linalg.norm(np.diff(ps, axis=0), axis=1).sum(), end=np.linalg.norm(e) * 100, end_rot=rot, still=still,
                gap=np.diff(t).max() * 1e3, img_cov=inside.mean() * 100, img_near=np.median(near[inside]),
                img_exact=np.mean(near[inside] < 1.0) * 100)


def ate(A, B):
    ta, pa, _ = A; tb, pb, _ = B; m = (ta >= tb[0]) & (ta <= tb[-1])
    X = pa[m]; Y = np.stack([np.interp(ta[m], tb, pb[:, i]) for i in range(3)], 1)
    ma, mb = X.mean(0), Y.mean(0); U, S, Vt = np.linalg.svd((X - ma).T @ (Y - mb)); Rm = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    e = np.linalg.norm((X - ma) @ Rm.T + mb - Y, axis=1); return np.sqrt((e ** 2).mean()) * 100


# ---------------------------------------------------------------- maps
def unpack_rgb(u32):
    return np.stack([(u32 >> 16) & 255, (u32 >> 8) & 255, u32 & 255], 1).astype(np.float32)


def odin_builtin_map():
    xs, cs = [], []
    for (b,) in rows('odin1', '/odin1/cloud_slam'):
        m = deserialize_message(b, PointCloud2)
        dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields], 'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
        a = np.frombuffer(bytes(m.data), dt); ok = np.isfinite(a['x'])
        xs.append(np.stack([a['x'][ok], a['y'][ok], a['z'][ok]], 1).astype(np.float32)); cs.append(np.ascontiguousarray(a['rgb'][ok]).view('<u4'))
    return np.concatenate(xs).astype(np.float64), np.concatenate(cs)


def map_stats(xyz, rgb, rng):
    v5 = np.unique(np.floor(xyz / 0.05).astype(np.int64), axis=0)
    n, med, p90 = mc.thickness(xyz, rng)
    colored = (rgb & 0xFFFFFF) != 0
    sel = rng.choice(len(xyz), min(len(xyz), 6_000_000), replace=False); sel = sel[colored[sel]]
    k = np.floor(xyz[sel] / 0.02).astype(np.int64); k = (k[:, 0] + 2 ** 20) * 2 ** 42 + (k[:, 1] + 2 ** 20) * 2 ** 21 + (k[:, 2] + 2 ** 20)
    gray = unpack_rgb(rgb[sel]) @ np.array([0.114, 0.587, 0.299], np.float32)   # packed as 0x00RRGGBB
    o = np.argsort(k, kind='stable'); k, gray = k[o], gray[o]
    u, s0, cnt = np.unique(k, return_index=True, return_counts=True)
    s1 = np.add.reduceat(gray, s0); s2 = np.add.reduceat(gray.astype(np.float64) ** 2, s0)
    sd = np.sqrt(np.maximum(s2 / cnt - (s1 / cnt) ** 2, 0)); good = cnt >= 8
    return dict(pts=len(xyz) / 1e6, colored=colored.mean() * 100, area=len(v5) * 0.0025, ppv=len(xyz) / len(v5),
                thick=med, thick90=p90, patches=n, col_sd=np.median(sd[good]), col_n=int(good.sum()))


if __name__ == '__main__':
    rng = np.random.default_rng(0); OUT = {}
    IMG = {d: images(d) for d in ('ss1', 'odin1')}
    print('images done', {d: IMG[d]['n'] for d in IMG}, flush=True)
    TR = {}
    for lab, (dev, tp, md) in SRC.items():
        TR[lab] = tum(tp) if tp else odom('odin1', '/odin1/odometry')
    hf = odom('odin1', '/odin1/odometry_highfreq')
    PS = {lab: pose_stats(TR[lab], IMG[SRC[lab][0]]['t']) for lab in SRC}
    PS['Odin1 自带算法']['rate_hf'] = 1 / np.median(np.diff(hf[0])); PS['Odin1 自带算法']['jit_hf'] = mc.jitter(hf[0], hf[1])
    AT = {'SS1+FL2 实时': ate(TR['SS1+FL2 实时'], TR['SS1+FL2 离线']), 'SS1+FL2 离线': ate(TR['SS1+FL2 离线'], TR['SS1+FL2 实时']),
          'Odin1+FL2 实时': ate(TR['Odin1+FL2 实时'], TR['Odin1 自带算法']), 'Odin1+FL2 离线': ate(TR['Odin1+FL2 离线'], TR['Odin1 自带算法']),
          'Odin1 自带算法': ate(TR['Odin1 自带算法'], TR['Odin1+FL2 离线'])}
    print('poses done', flush=True)
    MS = {}
    for lab, (dev, tp, md) in SRC.items():
        xyz, rgb = mc.read_pcd(f'{md}/all_raw_points.pcd') if md else odin_builtin_map()
        MS[lab] = map_stats(xyz, rgb, rng); del xyz, rgb
        print('map', lab, {k: round(v, 2) for k, v in MS[lab].items()}, flush=True)
    for d in IMG: IMG[d].pop('t')
    OUT = dict(img=IMG, pose=PS, ate=AT, map=MS)
    json.dump(OUT, open(f'{H}/livo_ws/runs/gs_compare.json', 'w'), ensure_ascii=False, indent=1, default=float)
    labs = list(SRC); W = 16
    L = [f'{"":30s}' + ''.join(f' | {l:>{W}s}' for l in labs)]
    row = lambda name, f: L.append(f'{name:30s}' + ''.join(f' | {f(l):>{W}s}' for l in labs))
    I = lambda l: IMG[SRC[l][0]]
    row('图像 分辨率/帧率', lambda l: f'{I(l)["res"]} {I(l)["rate"]:.1f}Hz')
    row('图像 清晰度中位/p10', lambda l: f'{I(l)["sharp"]:.0f} / {I(l)["sharp_p10"]:.0f}')
    row('运动模糊比(快转/静止)', lambda l: f'{I(l)["blur_ratio"]:.2f} (n={I(l)["n_fast"]})')
    row('偏糊帧比例', lambda l: f'{I(l)["blurred"]:.0f}%')
    row('亮度 中位/帧间变化p95', lambda l: f'{I(l)["bright"]:.0f} / {I(l)["dbright_p95"]:.1f}')
    row('过曝/欠曝像素', lambda l: f'{I(l)["sat"]:.2f}% / {I(l)["dark"]:.2f}%')
    row('白平衡帧间变化p95', lambda l: f'{I(l)["wb_p95"]:.3f}')
    P = lambda l: PS[l]
    row('位姿频率', lambda l: f'{P(l)["rate"]:.1f} Hz')
    row('图像到最近位姿 中位', lambda l: f'{P(l)["img_near"]:.1f} ms ({P(l)["img_exact"]:.0f}% <1ms)')
    row('位置抖动', lambda l: f'{P(l)["jit"]:.1f} mm')
    row('姿态抖动', lambda l: f'{P(l)["rjit"]:.3f} deg')
    row('路径 / 首尾差', lambda l: f'{P(l)["path"]:.1f}m {P(l)["end"]:.1f}cm {P(l)["end_rot"]:.1f}d')
    row('ATE 对比', lambda l: f'{AT[l]:.1f} cm')
    M = lambda l: MS[l]
    row('地图点数 / 着色', lambda l: f'{M(l)["pts"]:.1f}M {M(l)["colored"]:.0f}%')
    row('覆盖面积 / 每体素点数', lambda l: f'{M(l)["area"]:.0f}m2 {M(l)["ppv"]:.0f}')
    row('平面厚度 中位/p90', lambda l: f'{M(l)["thick"]:.1f}/{M(l)["thick90"]:.1f} mm')
    row('颜色一致性(灰度std)', lambda l: f'{M(l)["col_sd"]:.1f}')
    txt = '\n'.join(L); print(txt); open(f'{H}/livo_ws/runs/gs_compare.txt', 'w').write(txt)
