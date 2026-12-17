"""Keeps track of how densely each part of the object has been scanned so far.

Why: 3 mm coverage fails where points are too far apart (we measured this:
failed spots had their nearest point about 5 mm away sideways, but only about
1 mm off the surface). So the planner needs to know WHERE the cloud is still
thin, and send the next scans there.

How: every kept point is counted in a 15 cm cube ("voxel"). We also remember
roughly which way the scanner was looking (6 direction bins), so the two faces
of a thin part (top and bottom of a wing) are counted separately.
Everything here comes from the planner's own measured points - never the STL.
"""
import numpy as np
import open3d as o3d

VOX = 0.15
DIRS = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
_OFF = 1 << 19          # 20 bits per axis: +-78 km at 15 cm, and code*6 still fits in int64


def _encode(k):
    k = k + _OFF
    return (k[:, 0] << 40) | (k[:, 1] << 20) | k[:, 2]


def _decode(c):
    m = (1 << 20) - 1
    return np.stack([(c >> 40) & m, (c >> 20) & m, c & m], 1) - _OFF


class DensityTracker:
    def __init__(self):
        self._codes, self._counts, self._pending = [], [], 0

    def add(self, pts, sensor_pos, weights=None):
        """Count points per voxel and per 'looking direction' bin. weights: how
        many raw points each given point stands for (per-scan voxel averages)."""
        if len(pts) == 0:
            return
        k = np.floor(pts / VOX).astype(np.int64)
        v = np.asarray(sensor_pos, float) - pts            # from the point back to the scanner
        ax = np.abs(v).argmax(1)
        b = ax * 2 + (v[np.arange(len(v)), ax] < 0)
        code = _encode(k) * 6 + b
        if weights is None:
            u, c = np.unique(code, return_counts=True)
        else:
            order = np.argsort(code)
            cs = code[order]
            st = np.flatnonzero(np.r_[True, cs[1:] != cs[:-1]])
            u = cs[st]
            c = np.add.reduceat(np.asarray(weights, np.int64)[order], st)
        self._codes.append(u)
        self._counts.append(c)
        self._pending += len(u)
        if self._pending > 4_000_000:
            self._reduce()

    def _reduce(self):
        if len(self._codes) <= 1:
            return
        c = np.concatenate(self._codes)
        n = np.concatenate(self._counts)
        u, inv = np.unique(c, return_inverse=True)
        self._codes, self._counts = [u], [np.bincount(inv.ravel(), weights=n).astype(np.int64)]
        self._pending = len(u)

    def model(self, min_count=20):
        """Voxel centres that hold enough points, their surface normals, and
        counts per direction bin: (P, N, C) with C shaped (n, 6)."""
        self._reduce()
        if not self._codes:
            return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 6))
        code, cnt = self._codes[0], self._counts[0]
        vox, b = code // 6, code % 6
        u, inv = np.unique(vox, return_inverse=True)
        C = np.zeros((len(u), 6))
        np.add.at(C, (inv.ravel(), b), cnt)
        keep = C.sum(1) >= min_count
        u, C = u[keep], C[keep]
        P = (_decode(u) + 0.5) * VOX
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.5, max_nn=24))
        return P, np.asarray(pc.normals), C


def side_density(N, C):
    """Points per square metre already on each face (+normal side, -normal side)."""
    dots = N @ DIRS.T                                       # (n, 6)
    plus = (C * (dots > 0.2)).sum(1)
    minus = (C * (dots < -0.2)).sum(1)
    return np.stack([plus, minus], 1) / (VOX * VOX)
