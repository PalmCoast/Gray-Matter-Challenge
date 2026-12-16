"""EVALUATION ONLY - scores the output against the true object, like the judges.

Never imported by planner/. Rules as published in the brief:
  * a surface point is covered when a cloud point is within 3 mm of it;
  * cloud points more than 100 mm from the true surface are ignored;
  * points 3-100 mm away do not cover, but do count in the RMS error.
We also report 10 mm and 100 mm coverage to see how close we are.

Works tile by tile so memory stays bounded even for tens of millions of points.
"""
import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import cKDTree

from planner.cloud_store import TILE_M


def score(true_mesh, merged_files, n_samples=1_000_000, seed=1):
    rng_state = np.random.get_state()
    np.random.seed(seed)
    samples, _ = trimesh.sample.sample_surface(true_mesh, n_samples)
    np.random.set_state(rng_state)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(
        o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(true_mesh.vertices),
                                  o3d.utility.Vector3iVector(true_mesh.faces))))
    tiles = {}
    for f in merged_files:
        a = np.load(f, mmap_mode="r")
        if len(a) == 0:
            continue
        key = (int(np.floor(a["x"][0] / TILE_M)), int(np.floor(a["y"][0] / TILE_M)))
        tiles[key] = f
    best = np.full(len(samples), np.inf)
    sq_sum, n_rms, n_total, n_stray = 0.0, 0, 0, 0
    sx = np.floor(samples[:, 0] / TILE_M).astype(int)
    sy = np.floor(samples[:, 1] / TILE_M).astype(int)
    for (tx, ty), f in tiles.items():
        a = np.load(f)
        xyz = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)
        d = scene.compute_distance(o3d.core.Tensor(xyz.astype(np.float32))).numpy()
        n_total += len(xyz)
        good = d <= 0.100
        n_stray += int((~good).sum())
        sq_sum += float((d[good] ** 2).sum())
        n_rms += int(good.sum())
        pts = xyz[good]
        if len(pts) == 0:
            continue
        # Samples in this tile or within 10 cm of it can be covered by these points.
        sel = np.flatnonzero((samples[:, 0] > tx * TILE_M - 0.1) & (samples[:, 0] < (tx + 1) * TILE_M + 0.1) &
                             (samples[:, 1] > ty * TILE_M - 0.1) & (samples[:, 1] < (ty + 1) * TILE_M + 0.1))
        if len(sel) == 0:
            continue
        dist, _ = cKDTree(pts).query(samples[sel], distance_upper_bound=0.100)
        best[sel] = np.minimum(best[sel], dist)
    out = {f"coverage_{mm}mm_pct": round(float(np.mean(best <= mm / 1000) * 100), 2) for mm in (3, 10, 100)}
    out.update(rms_mm=round(float(np.sqrt(sq_sum / max(n_rms, 1)) * 1000), 2),
               cloud_points=n_total, points_over_100mm=n_stray, surface_samples=n_samples,
               object_area_m2=round(float(true_mesh.area), 1))
    return out
