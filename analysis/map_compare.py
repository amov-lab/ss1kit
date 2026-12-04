"""Compare two FAST-LIVO2 map folders (all_raw_points.pcd, all_downsampled_points.pcd, <traj>.txt, live_pc.log).

usage: python3 map_compare.py <label1>=<dir1> <label2>=<dir2>
Map: raw points, occupied 5 cm voxels (surface coverage), extent, raw points per voxel, plane thickness (local PCA on
     the raw map), fraction of points with a valid color.
Trajectory: duration, path, |end-start|, max gap, high-frequency jitter.  Live log: sync warnings.
Runs that were not recorded at the same time cover different paths, so coverage/extent compare only roughly.
"""
import sys, glob, re, numpy as np
from scipy.spatial import cKDTree


def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = b''
        while not hdr.endswith(b'DATA binary\n'):
            hdr += f.read(1)
        n = int([l for l in hdr.split(b'\n') if l.startswith(b'POINTS')][0].split()[1])
        a = np.frombuffer(f.read(n * 16), np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')]))
    return np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64), a['rgb']


def thickness(xyz, rng, nq=8000, r=0.10, minpts=40, thin=0.005):
    """1-sigma thickness of planar patches (radius r). The raw map is first thinned to <= 1 point per 5 mm voxel:
    live maps keep every scan taken while standing still, which makes some areas extremely dense (slow, and patches
    of fixed point count would shrink to a few mm). Planar = 2-D spread and flat."""
    x = xyz[rng.permutation(len(xyz))]
    _, keep = np.unique(np.floor(x / thin).astype(np.int64), axis=0, return_index=True); x = x[keep]
    tree = cKDTree(x); q = x[rng.choice(len(x), min(nq, len(x)), replace=False)]; th = []
    for nb in tree.query_ball_point(q, r):
        if len(nb) < minpts:
            continue
        ev = np.linalg.eigvalsh(np.cov((x[nb] - x[nb].mean(0)).T))
        if ev[1] > 0.25 * ev[2] and ev[0] < 0.05 * ev[1]:
            th.append(np.sqrt(ev[0]))
    th = np.array(th)
    return len(th), np.median(th) * 1000, np.percentile(th, 90) * 1000


def jitter(t, p, win=0.5):
    c = np.cumsum(np.vstack([np.zeros(3), p]), 0)
    lo = np.searchsorted(t, t - win / 2); hi = np.searchsorted(t, t + win / 2)
    return np.sqrt((np.linalg.norm(p - (c[hi] - c[lo]) / (hi - lo)[:, None], axis=1) ** 2).mean()) * 1000


rng = np.random.default_rng(0); R = {}
for arg in sys.argv[1:]:
    lab, d = arg.split('=', 1)
    raw, rgb = read_pcd(f'{d}/all_raw_points.pcd'); ds, _ = read_pcd(f'{d}/all_downsampled_points.pcd')
    tr = np.loadtxt([f for f in glob.glob(f'{d}/*.txt')][0]); t, p = tr[:, 0], tr[:, 1:4]
    log = open(f'{d}/live_pc.log', errors='replace').read()
    dl = np.array([float(m[1]) for m in re.finditer(r'not synced! delta time: (-?[\d.]+)', log)])
    npl, med, p90 = thickness(raw, rng)
    path = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    R[lab] = [
        ('raw points', f'{len(raw) / 1e6:.2f} M'),
        ('5 cm voxels (surface coverage)', f'{len(ds) / 1e3:.0f} k  (~{len(ds) * 0.0025:.0f} m^2)'),
        ('extent (1-99 %)', ' x '.join(f'{v:.1f}' for v in np.percentile(ds, 99, 0) - np.percentile(ds, 1, 0)) + ' m'),
        ('raw points per voxel', f'{len(raw) / len(ds):.0f}'),
        ('raw points per m of path', f'{len(raw) / path / 1e6:.2f} M/m'),
        ('plane thickness 1 sigma median', f'{med:.1f} mm'),
        ('plane thickness p90', f'{p90:.1f} mm'),
        ('plane patches found', f'{npl}'),
        ('colored points', f'{np.mean((rgb & 0xFFFFFF) != 0) * 100:.0f} %'),
        ('trajectory duration / poses', f'{t[-1] - t[0]:.0f} s / {len(t)}'),
        ('path length', f'{path:.2f} m'),
        ('|end - start|', f'{np.linalg.norm(p[-1] - p[0]) * 100:.1f} cm ({np.linalg.norm(p[-1] - p[0]) / path * 100:.2f} % of path)'),
        ('max pose gap', f'{np.diff(t).max() * 1e3:.0f} ms'),
        ('position jitter (vs 0.5 s mean)', f'{jitter(t, p):.2f} mm'),
        ('"not synced" warnings', f'{len(dl)}  ({len(dl) / (t[-1] - t[0]):.1f}/s)' + (f', delta {dl.min():+.2f}..{dl.max():+.2f} s' if len(dl) else '')),
    ]
labs = list(R)
print(f'{"":34s}' + ''.join(f' | {l:>34s}' for l in labs)); print('-' * (34 + 37 * len(labs)))
for i, (k, _) in enumerate(R[labs[0]]):
    print(f'{k:34s}' + ''.join(f' | {R[l][i][1]:>34s}' for l in labs))
