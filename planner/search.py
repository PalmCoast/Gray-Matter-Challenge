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


def candidate_stations(model, floor, cfg, robot_top, spacing_scale=1.0):
    """Possible robot stops, spaced to suit the object's size.

    Small part -> stops about 1 m apart, close in.
    787        -> stops about 6 m apart, spread around and underneath.
    """
    lo, hi = extent(model)
    E = float(max(hi[0] - lo[0], hi[1] - lo[1]))
    spacing = float(np.clip(0.15 * E * spacing_scale, 0.8, 6.0))
    standoff = float(np.clip(0.3 * E, 1.5, 6.0))
    xs = np.arange(lo[0] - standoff, hi[0] + standoff + 1e-6, spacing)
    ys = np.arange(lo[1] - standoff, hi[1] + standoff + 1e-6, spacing)
    C = np.array([(x, y) for x in xs for y in ys])
    # Plus rings of stops around the object at 1x, 1.6x and 2.5x the standoff,
    # 16 directions each. In a corner or against a wall most close grid stops
    # are blocked; the rings still offer views from the open sides.
    ctr = (lo[:2] + hi[:2]) / 2
    half = max(hi[0] - lo[0], hi[1] - lo[1]) / 2
    ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    rings = [ctr + (half + standoff * f) * np.stack([np.cos(ang), np.sin(ang)], 1) for f in (1.0, 1.6, 2.5)]
    C = np.vstack([C] + rings)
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


# ---------------------------------------------------------------------------
# Phase 2: density-driven view selection (used for robots AND the crane).
# ---------------------------------------------------------------------------
def predicted_density(stations, P, N, step_deg, mount, view_range):
    """For each station, roughly how many points per m2 one high-res scan
    would put on each object face, ignoring occlusion.

    One beam covers about (range x step)^2 / cos(incidence) square metres,
    so density = cos(incidence) / (range x step)^2. Returns a list of
    (density (n,), side (n,)) per station, side 0 = +normal face, 1 = -normal face.
    """
    step = np.deg2rad(step_deg)
    out = []
    sin60 = np.sin(np.deg2rad(60))
    for s in stations:
        v = s - P
        d = np.maximum(np.linalg.norm(v, axis=1), 1e-6)
        cosang = np.einsum("ij,ij->i", v, N) / d
        up = v[:, 2] / d                      # > 0 when the point is below the scanner
        el_ok = up < sin60 if mount == "upright" else -up < sin60   # stay out of the blind cone
        ok = (d > 1.0) & (d < view_range) & (np.abs(cosang) > 0.17) & el_ok
        dens = np.where(ok, np.abs(cosang) / (d * step) ** 2, 0.0).astype(np.float32)
        out.append((dens, (cosang < 0).astype(np.int8)))
    return out


def choose_views(stations, P, N, acc, step_deg, mount, view_range, target, max_n, min_gain_frac=0.002):
    """Greedy next-best-view on the faces that are still THIN.

    acc[p, side] is how 'done' each face is (measured density / target, capped
    at 1). A station's gain is the extra 'doneness' it would add. We pick the
    best station, add its predicted density, and repeat. acc is updated in place.
    """
    if len(stations) == 0 or len(P) == 0 or max_n <= 0:
        return []
    pred = predicted_density(stations, P, N, step_deg, mount, view_range)
    idx = np.arange(len(P))
    chosen = []
    floor_gain = min_gain_frac * len(P)
    for _ in range(max_n):
        best, best_gain = -1, floor_gain
        for k, (dens, side) in enumerate(pred):
            if k in chosen:
                continue
            g = np.minimum(dens / target, 1 - acc[idx, side]).sum()
            if g > best_gain:
                best, best_gain = k, g
        if best < 0:
            break
        dens, side = pred[best]
        acc[idx, side] = np.minimum(1, acc[idx, side] + dens / target)
        chosen.append(best)
    return [stations[k] for k in chosen]


def crane_candidates(P, cfg):
    """Grid of crane stops over the object, spacing scaled to its size, skipping
    stops where the object reaches too close below the scanner (e.g. a tall tail)."""
    c = cfg["crane_scanner"]
    z = c["units"][0]["z"]
    lo, hi = P.min(0), P.max(0)
    size = float(np.max(hi[:2] - lo[:2]))
    spacing = float(np.clip(0.12 * size, 1.0, 8.0))
    xs = np.arange(lo[0] - spacing / 2, hi[0] + spacing / 2 + 1e-6, spacing)
    ys = np.arange(lo[1] - spacing / 2, hi[1] + spacing / 2 + 1e-6, spacing)
    xs = np.clip(xs, *c["bridge_x_range_m"])
    ys = np.clip(ys, *c["trolley_y_range_m"])
    out = []
    for x in np.unique(xs):
        for y in np.unique(ys):
            near = np.linalg.norm(P[:, :2] - [x, y], axis=1) < 2.0
            if near.any() and P[near, 2].max() > z - 1.5:
                continue                      # too close above the object: not allowed
            out.append(np.array([x, y, z]))
    return out, spacing


def crane_path_clear(a, b, P, z, margin=1.5):
    """True if the straight crane move a->b keeps 'margin' metres above the object sketch."""
    n = max(2, int(np.linalg.norm(b[:2] - a[:2]) / 0.5) + 1)
    for f in np.linspace(0, 1, n):
        q = a[:2] + f * (b[:2] - a[:2])
        near = np.linalg.norm(P[:, :2] - q, axis=1) < 1.5
        if near.any() and P[near, 2].max() > z - margin:
            return False
    return True


def add_missing_sides(chosen, C, centre, z, n_sectors=4):
    """Make sure the object is seen from every side we can reach.

    The far survey scans only sketch the faces they could see, so the
    next-best-view score cannot value faces nobody has seen yet. Rule: split
    the directions around the object into 4 quarters; any quarter with no
    chosen stop gets the reachable candidate closest to the object."""
    chosen = list(chosen)
    if len(C) == 0:
        return chosen
    def sector(p):
        a = np.arctan2(p[1] - centre[1], p[0] - centre[0])
        return int(((a + np.pi) / (2 * np.pi) * n_sectors)) % n_sectors
    have = {sector(c) for c in chosen}
    d = np.linalg.norm(np.asarray(C)[:, :2] - centre[:2], axis=1)
    for k in np.argsort(d):
        sct = sector(C[k])
        if sct not in have:
            chosen.append(np.array([C[k][0], C[k][1], z]))
            have.add(sct)
    return chosen
