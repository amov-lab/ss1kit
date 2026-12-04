"""Raw sensor comparison between several SS1 units (one full recording each; no SLAM involved).
Methods identical to sensor_compare.py (SS1 vs Odin1): static window from the gyro at the start of each recording.
Camera model per unit from the bag's own /ss1/camera1/color/camera_info. Also prints each unit's calibration.
usage: python3 units_compare.py <label>=<bag_name> ...   (report also saved to ~/livo_ws/runs/units_compare.txt)
"""
import sys, os, glob, sqlite3, io, contextlib, math, numpy as np, cv2
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu, CompressedImage, CameraInfo
from geometry_msgs.msg import TransformStamped

NPT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
ODIN_MIN_CONF = 0
DEV = {}
for arg in sys.argv[1:]:
    lab, name = arg.split('=', 1); bag = os.path.expanduser(f'~/livo_ws/bags/{name}')
    c = sqlite3.connect(glob.glob(f'{bag}/*.db3')[0])
    one = lambda t, T: (lambda r: deserialize_message(r[0], T) if r else None)(c.execute('select m.data from messages m join topics t on m.topic_id=t.id where t.name=? limit 1', (t,)).fetchone())
    ci = one('/ss1/camera1/color/camera_info', CameraInfo); lc = one('/ss1/camera1/extrinsics/lidar_to_color', TransformStamped)
    DEV[lab] = dict(bag=bag, name=name, cloud='/ss1/camera1/lidar/point_cloud', imu='/ss1/camera1/imu', img='/ss1/camera1/color/image_raw/compressed',
                    cam=dict(model='equidistant', w=ci.width, h=ci.height, fx=ci.k[0], fy=ci.k[4], cx=ci.k[2], cy=ci.k[5], k=list(ci.d[:4])),
                    lc=lc)


def rows(dev, topic):
    db = glob.glob(f'{DEV[dev]["bag"]}/*.db3')[0]; c = sqlite3.connect(db)
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    yield from c.execute('select data from messages where topic_id=? order by timestamp', (tid,))


st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def cloud_arr(m):
    dt = np.dtype({'names': [f.name for f in m.fields], 'formats': [NPT[f.datatype] for f in m.fields],
                   'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
    return np.frombuffer(bytes(m.data), dt)


def valid_xyz(dev, a):
    p = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)
    ok = np.isfinite(p).all(1) & (np.linalg.norm(p, axis=1) > 0.05)
    return p, ok


def static_window(t, w):
    """[t0, t1] at the start of the recording where the rig was still (|gyro| smoothed < 0.03 rad/s)."""
    n = np.linalg.norm(w - np.median(w[:200], 0), axis=1)
    k = max(1, int(0.2 / np.median(np.diff(t))))
    sm = np.convolve(n, np.ones(k) / k, 'same')
    i = np.argmax(sm > 0.03)
    return t[0] + 0.3, t[i] - 0.3


def theta_from_rd(rd, poly):   # invert theta_d(theta) (monotonic) by bisection
    lo, hi = 0.0, 2.5
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if poly(mid) < rd else (lo, mid)
    return lo


def cam_fov(c):
    if c['model'] == 'equidistant':
        k1, k2, k3, k4 = c['k']; poly = lambda th: th * (1 + k1 * th ** 2 + k2 * th ** 4 + k3 * th ** 6 + k4 * th ** 8)
    else:
        ks = c['k']; poly = lambda th: th + sum(k * th ** (i + 2) for i, k in enumerate(ks))
    th = lambda du, dv: theta_from_rd(np.hypot(du / c['fx'], dv / c['fy']), poly)
    h = th(c['cx'], 0) + th(c['w'] - c['cx'], 0); v = th(0, c['cy']) + th(0, c['h'] - c['cy'])
    d = th(c['cx'], c['cy']) + th(c['w'] - c['cx'], c['h'] - c['cy'])
    return np.degrees([h, v, d])


def lidar_fov(P):
    d = P / np.linalg.norm(P, axis=1, keepdims=True); m = d.mean(0); m /= np.linalg.norm(m)
    q = d - np.outer(d @ m, m); _, _, Vt = np.linalg.svd(q[::max(1, len(q) // 20000)], full_matrices=False)
    a1 = np.degrees(np.arctan2(d @ Vt[0], d @ m)); a2 = np.degrees(np.arctan2(d @ Vt[1], d @ m))
    f1 = np.percentile(a1, 99.5) - np.percentile(a1, 0.5); f2 = np.percentile(a2, 99.5) - np.percentile(a2, 0.5)
    return max(f1, f2), min(f1, f2), np.degrees(np.arccos(np.clip(d @ m, -1, 1))).max() * 2


def plane_noise(ref, qs, k=15):
    """signed point-to-plane residuals of query points vs local planes (PCA of k neighbours) of the reference frame."""
    tree = cKDTree(ref); res = []; rng = []
    for q in qs:
        dist, idx = tree.query(q, k)
        nb = ref[idx]; ce = nb.mean(1); X = nb - ce[:, None]
        ev, evec = np.linalg.eigh(np.einsum('nki,nkj->nij', X, X) / k)
        n = evec[:, :, 0]
        good = (ev[:, 0] < 0.05 * ev[:, 1]) & (ev[:, 1] > 0.1 * ev[:, 2]) & (dist[:, -1] < 0.15)
        r = np.einsum('ni,ni->n', q - ce, n)
        res.append(r[good]); rng.append(np.linalg.norm(q[good], axis=1))
    return np.concatenate(res), np.concatenate(rng)


rstd = lambda x: 1.4826 * np.median(np.abs(x - np.median(x)))   # robust sigma


def analyse(dev):
    D = DEV[dev]; R = {}; dev_kind = 'ss1'
    # ---------------- IMU ----------------
    ims = [deserialize_message(b, Imu) for (b,) in rows(dev, D['imu'])]
    ti = np.array([st(m.header) for m in ims])
    w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in ims])
    a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in ims])
    dti = np.diff(ti); fs = 1 / np.median(dti)
    s0, s1 = static_window(ti, w); S = (ti > s0) & (ti < s1)
    R['imu'] = dict(rate=fs, jitter_us=np.std(dti[dti < 1.5 * np.median(dti)]) * 1e6,
                    drops=int(np.sum(np.round(dti * fs) - 1).clip(0)), drop_pct=np.sum(np.round(dti * fs) - 1).clip(0) / len(ti) * 100,
                    static_s=s1 - s0, g_std=np.degrees(w[S].std(0)), a_std=a[S].std(0), g_bias=np.degrees(w[S].mean(0)),
                    g_nd=np.degrees(w[S].std(0)).mean() / np.sqrt(fs / 2) * 60,   # deg/sqrt(h) ~ ARW (white noise assumption)
                    a_nd=a[S].std(0).mean() / np.sqrt(fs / 2) * 1e6 / 9.80665,  # ug/sqrt(Hz)
                    g_norm=np.linalg.norm(a[S].mean(0)), g_peak=np.degrees(np.linalg.norm(w, axis=1).max()),
                    a_peak=np.linalg.norm(a, axis=1).max())
    # ---------------- LiDAR ----------------
    tc = []; npts = []; nval = []; span = []; rngs = []; fovpts = []; static = []; pix = []
    for j, (b,) in enumerate(rows(dev, D['cloud'])):
        m = deserialize_message(b, PointCloud2); arr = cloud_arr(m); t = st(m.header); tc.append(t)
        P, ok = valid_xyz(dev, arr); npts.append(len(arr)); nval.append(ok.sum())
        if dev_kind == 'ss1':
            pt = arr['timestamp'][ok] * 1e-6; span.append(pt.max() - pt.min())
        else:
            ot = arr['offset_time'][ok]; span.append(ot.max() - ot.min())
        r = np.linalg.norm(P[ok], axis=1); rngs.append(np.percentile(r, [50, 95, 99, 100]))
        if j % 20 == 0:
            fovpts.append(P[ok][::4])
        if s0 < t < s1:
            static.append(P[ok])
            if dev_kind == 'ss1':
                pix.append((arr['row_pos'][ok].astype(np.int64) * 10000 + arr['col_pos'][ok], r))
            else:
                pix.append((np.nonzero(ok)[0], r))   # point index; only meaningful if the scan pattern repeats
    tc = np.array(tc); dtc = np.diff(tc); rngs = np.array(rngs)
    f_big, f_small, f_cone = lidar_fov(np.concatenate(fovpts))
    # static noise: reference = first static frame, queries = the others (subsampled)
    rng_ = np.random.default_rng(0)
    qs = [s[rng_.choice(len(s), min(len(s), 15000), replace=False)] for s in static[1:]]
    res, rr = plane_noise(static[0], qs)
    bins = [(0, 2), (2, 4), (4, 8), (8, 50)]
    noise_bins = {f'{lo}-{hi} m': (rstd(res[(rr >= lo) & (rr < hi)]) * 1000, int(((rr >= lo) & (rr < hi)).sum()))
                  for lo, hi in bins if ((rr >= lo) & (rr < hi)).sum() > 200}
    # per-pixel / per-index temporal range std
    keys = np.concatenate([k for k, _ in pix]); vals = np.concatenate([v for _, v in pix])
    o = np.argsort(keys, kind='stable'); keys, vals = keys[o], vals[o]
    u, start, cnt = np.unique(keys, return_index=True, return_counts=True)
    sel = cnt >= max(5, len(pix) // 2)
    sums = np.add.reduceat(vals, start); sq = np.add.reduceat(vals ** 2, start)
    mean = sums / cnt; sd = np.sqrt(np.maximum(sq / cnt - mean ** 2, 0))
    pix_bins = {f'{lo}-{hi} m': np.median(sd[sel & (mean >= lo) & (mean < hi)]) * 1000
                for lo, hi in bins if (sel & (mean >= lo) & (mean < hi)).sum() > 200}
    R['lidar'] = dict(rate=1 / np.median(dtc), drops=int(np.sum(np.round(dtc / np.median(dtc)) - 1)), frames=len(tc),
                      pts=np.median(npts), valid=np.median(nval), span_ms=np.median(span) * 1e3,
                      fov=(f_big, f_small, f_cone), density=np.median(nval) / (f_big * f_small),
                      rng=np.median(rngs, 0), rng_max=rngs[:, 3].max(), static_frames=len(static),
                      noise=noise_bins, noise_all=rstd(res) * 1000, pix=pix_bins, pix_n=int(sel.sum()))
    # ---------------- camera ----------------
    c = D['cam']; ti_img = []; bright = []; black = []; sharp_s = []; sharp_m = []; size = []
    wn = np.linalg.norm(w, axis=1)
    for j, (b,) in enumerate(rows(dev, D['img'])):
        m = deserialize_message(b, CompressedImage); t = st(m.header); ti_img.append(t); size.append(len(m.data))
        if j % 2:
            continue
        g = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        if j % 10 == 0:
            bright.append(g.mean()); black.append((g < 8).mean())
        gc = g[g.shape[0] // 4:3 * g.shape[0] // 4, g.shape[1] // 4:3 * g.shape[1] // 4]
        gc = cv2.resize(gc, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        lv = cv2.Laplacian(gc, cv2.CV_64F).var()
        wi = np.interp(t, ti, wn)
        if s0 < t < s1:
            sharp_s.append(lv)
        elif wi > 1.5:    # fast rotation (>86 deg/s)
            sharp_m.append(lv)
    ti_img = np.array(ti_img); dtm = np.diff(ti_img)
    dsync = np.array([np.abs(tc - t).min() * np.sign(t - tc[np.abs(tc - t).argmin()]) for t in ti_img]) * 1e3
    R['cam'] = dict(res=(c['w'], c['h']), rate=1 / np.median(dtm), drops=int(np.sum(np.round(dtm / np.median(dtm)) - 1)),
                    fov=cam_fov(c), bright=np.median(bright), black=np.median(black) * 100,
                    sharp_s=np.median(sharp_s), sharp_m=np.median(sharp_m) if sharp_m else np.nan, n_m=len(sharp_m),
                    jpeg_kb=np.median(size) / 1e3,
                    sync_paired=np.median(np.abs(dsync)[np.abs(dsync) < 25]), sync_frac=np.mean(np.abs(dsync) < 2) * 100)
    return R



def qang(q):
    return math.degrees(2 * math.acos(min(1.0, abs(q.w))))


out = io.StringIO()
labs = list(DEV)
with contextlib.redirect_stdout(out):
    A = {d: analyse(d) for d in labs}
    W = 26
    row = lambda label, f: print(f'{label:34s} | ' + ' | '.join(f'{f(d):>{W}s}' for d in labs))
    print(f'{"":34s} | ' + ' | '.join(f'{d:>{W}s}' for d in labs))
    row('recording', lambda d: DEV[d]['name'])
    print('-' * (37 + (W + 3) * len(labs))); print('Calibration (from each unit\'s driver)')
    K = lambda d: DEV[d]['cam']
    row('fx / fy', lambda d: f'{K(d)["fx"]:.2f} / {K(d)["fy"]:.2f}')
    row('cx / cy', lambda d: f'{K(d)["cx"]:.2f} / {K(d)["cy"]:.2f}')
    row('k1 k2 k3 k4', lambda d: ' '.join(f'{v:+.4f}' for v in K(d)['k']))
    row('lidar->color rotation', lambda d: f'{qang(DEV[d]["lc"].transform.rotation):.3f} deg')
    row('lidar->color translation', lambda d: (lambda t: f'[{t.x*1e3:+.2f} {t.y*1e3:+.2f} {t.z*1e3:+.2f}] mm')(DEV[d]['lc'].transform.translation))
    print('LiDAR')
    L = lambda d: A[d]['lidar']
    row('frame rate / dropped frames', lambda d: f'{L(d)["rate"]:.2f} Hz / {L(d)["drops"]} of {L(d)["frames"]}')
    row('points per frame (raw / valid)', lambda d: f'{L(d)["pts"]:.0f} / {L(d)["valid"]:.0f}')
    row('scan duration (point time span)', lambda d: f'{L(d)["span_ms"]:.1f} ms')
    row('FOV wide x narrow (cone)', lambda d: f'{L(d)["fov"][0]:.0f} x {L(d)["fov"][1]:.0f} deg ({L(d)["fov"][2]:.0f})')
    row('range p50 / p95 (per frame)', lambda d: f'{L(d)["rng"][0]:.2f} / {L(d)["rng"][1]:.2f} m')
    row('max range seen', lambda d: f'{L(d)["rng_max"]:.1f} m')
    row('static frames used for noise', lambda d: f'{L(d)["static_frames"]}')
    row('plane noise 1 sigma (all)', lambda d: f'{L(d)["noise_all"]:.1f} mm')
    for b in ('0-2 m', '2-4 m', '4-8 m'):
        row(f'  plane noise {b}', lambda d: (f'{L(d)["noise"][b][0]:.1f} mm (n={L(d)["noise"][b][1]})' if b in L(d)['noise'] else '-'))
    for b in ('0-2 m', '2-4 m', '4-8 m'):
        row(f'  temporal range std {b}', lambda d: (f'{L(d)["pix"][b]:.1f} mm' if b in L(d)['pix'] else '-'))
    print('IMU')
    I = lambda d: A[d]['imu']
    row('rate / jitter', lambda d: f'{I(d)["rate"]:.1f} Hz / {I(d)["jitter_us"]:.0f} us')
    row('dropped samples', lambda d: f'{I(d)["drops"]} ({I(d)["drop_pct"]:.2f}%)')
    row('static window', lambda d: f'{I(d)["static_s"]:.1f} s')
    row('gyro noise std xyz', lambda d: ' '.join(f'{v:.3f}' for v in I(d)['g_std']) + ' d/s')
    row('gyro ~ARW (white)', lambda d: f'{I(d)["g_nd"]:.2f} deg/sqrt(h)')
    row('gyro bias xyz', lambda d: ' '.join(f'{v:+.3f}' for v in I(d)['g_bias']) + ' d/s')
    row('accel noise std xyz', lambda d: ' '.join(f'{v * 1000:.1f}' for v in I(d)['a_std']) + ' mm/s2')
    row('accel ~noise density', lambda d: f'{I(d)["a_nd"]:.0f} ug/sqrt(Hz)')
    row('gravity magnitude (static)', lambda d: f'{I(d)["g_norm"]:.3f} ({(I(d)["g_norm"] / 9.794 - 1) * 100:+.1f}%)')
    row('peak gyro / accel in recording', lambda d: f'{I(d)["g_peak"]:.0f} d/s / {I(d)["a_peak"]:.1f} m/s2')
    print('Camera')
    C = lambda d: A[d]['cam']
    row('resolution / rate / dropped', lambda d: f'{C(d)["res"][0]}x{C(d)["res"][1]} / {C(d)["rate"]:.1f} Hz / {C(d)["drops"]}')
    row('FOV H x V (diag)', lambda d: f'{C(d)["fov"][0]:.0f} x {C(d)["fov"][1]:.0f} ({C(d)["fov"][2]:.0f}) deg')
    row('mean brightness (0-255)', lambda d: f'{C(d)["bright"]:.0f}')
    row('black pixels', lambda d: f'{C(d)["black"]:.1f}%')
    row('sharpness static (Laplacian var)', lambda d: f'{C(d)["sharp_s"]:.0f}')
    row('sharpness fast rotation', lambda d: f'{C(d)["sharp_m"]:.0f} (n={C(d)["n_m"]})')
    row('JPEG size (recorded)', lambda d: f'{C(d)["jpeg_kb"]:.0f} kB')
    row('image vs nearest cloud stamp', lambda d: f'{C(d)["sync_paired"]:.2f} ms, {C(d)["sync_frac"]:.0f}% <2ms')
print(out.getvalue())
os.makedirs(os.path.expanduser('~/livo_ws/runs'), exist_ok=True)
open(os.path.expanduser('~/livo_ws/runs/units_compare.txt'), 'w').write(out.getvalue())
