"""Find the object, measure how big it is, and choose where the robots scan.

Nothing here knows the object's shape in advance. Everything is built from
laser returns that did not land on the hangar.
"""
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def object_model(points, voxel=0.15):
    """A light 'sketch' of the object from the first scans.

    Thins the returns to 15 cm, throws away lonely stray points, and works out
    a surface direction (normal) for each remaining point.
    """
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points.astype(np.float64)))
    pcd = pcd.voxel_down_sample(voxel)
    if len(pcd.points) > 20:
        pcd, _ = pcd.remove_radius_outlier(nb_points=3, radius=voxel * 3)
    if len(pcd.points) < 5:
        return None
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 4, max_nn=30))
    return pcd


def extent(model):
    pts = np.asarray(model.points)
    return pts.min(0), pts.max(0)


def candidate_stations(model, floor, cfg, robot_top):
    """Possible robot stops, spaced to suit the object's size.

    Small part -> stops about 1 m apart, close in.
    787        -> stops about 6 m apart, spread around and underneath.
    """
    lo, hi = extent(model)
    E = float(max(hi[0] - lo[0], hi[1] - lo[1]))
    spacing = float(np.clip(0.15 * E, 0.8, 6.0))
    standoff = float(np.clip(0.3 * E, 1.5, 6.0))
    xs = np.arange(lo[0] - standoff, hi[0] + standoff + 1e-6, spacing)
    ys = np.arange(lo[1] - standoff, hi[1] + standoff + 1e-6, spacing)
    C = np.array([(x, y) for x in xs for y in ys])
    inside = floor.inside[floor.idx(C)]
    C = C[inside]
    # Keep only stops that are clear of every sensed object point low enough to hit the robot.
    pts = np.asarray(model.points)
    low = pts[pts[:, 2] < robot_top + 0.3]
    if len(low):
        d, _ = cKDTree(low[:, :2]).query(C, k=1)
        C = C[d > cfg["planning"]["robot_clearance_m"] + 0.25]
    return C, dict(object_size_m=round(E, 2), spacing_m=round(spacing, 2), standoff_m=round(standoff, 2))


def choose_stations(model, C, scanner_z, view_range, max_n):
    """Greedy 'next best view': repeatedly pick the stop that sees the most
    not-yet-covered surface (counting both faces of thin parts like wings),
    weighting close views higher because close views give denser, cleaner points.
    """
    P = np.asarray(model.points)
    N = np.asarray(model.normals)
    if len(C) == 0:
        return []
    S = np.column_stack([C, np.full(len(C), scanner_z)])
    # quality[s, p, side]: how well stop s sees point p from its +normal or -normal side
    acc = np.zeros((len(P), 2))
    q_all = []
    for s in S:
        v = s - P
        d = np.linalg.norm(v, axis=1)
        cosang = np.einsum("ij,ij->i", v, N) / np.maximum(d, 1e-6)
        el_ok = (v[:, 2] / np.maximum(d, 1e-6)) < np.sin(np.deg2rad(60))  # point not in the 60 deg blind cone under the scanner
        ok = (d > 1.0) & (d < view_range) & (np.abs(cosang) > 0.25) & el_ok
        q = np.where(ok, np.minimum(1.0, (6.0 / np.maximum(d, 1e-6)) ** 2), 0.0)
        side = (cosang > 0).astype(int)
        q_all.append((q, side))
    chosen = []
    total = len(P) * 2
    for _ in range(max_n):
        best, best_gain = -1, 0.0
        for k, (q, side) in enumerate(q_all):
            if k in chosen:
                continue
            cur = acc[np.arange(len(P)), side]
            gain = np.minimum(q, 1 - cur).sum()
            if gain > best_gain:
                best, best_gain = k, gain
        if best < 0 or best_gain < 0.002 * total:
            break
        q, side = q_all[best]
        acc[np.arange(len(P)), side] = np.minimum(1, acc[np.arange(len(P)), side] + q)
        chosen.append(best)
    return [S[k] for k in chosen]


def is_under_object(model, xy, robot_top):
    """True if sensed object points hang over this spot (e.g. under a wing)."""
    P = np.asarray(model.points)
    near = np.linalg.norm(P[:, :2] - xy, axis=1) < 3.0
    return bool((P[near, 2] > robot_top).any())
