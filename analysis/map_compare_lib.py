"""Functions of map_compare.py (read_pcd, thickness, jitter) for reuse without running its CLI."""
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


