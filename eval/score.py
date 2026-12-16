"""EVALUATION ONLY - uses the true object shape, like the judges' scoring.

Never call this from planner/. It answers: what share of the true surface has a
scan point within 3 mm (the 30 % coverage score), and within 10 mm / 100 mm.

How it works (as other candidates describe the judges' scorer):
  1. Spread many sample points evenly over the true surface.
  2. Throw out scan points more than 100 mm from the surface (strays).
  3. A surface sample is 'covered at X mm' if the nearest remaining scan point
     is within X mm.
"""
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def score_coverage(true_mesh, cloud, n_surface_samples=300_000, seed=1):
    o3d.utility.random.seed(seed)
    surface = np.asarray(true_mesh.sample_points_uniformly(n_surface_samples).points)

    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(true_mesh))
    d_cloud = scene.compute_distance(o3d.core.Tensor(cloud.astype(np.float32))).numpy()
    kept = cloud[d_cloud <= 0.100]

    result = {"scan_points": int(len(cloud)), "stray_points_over_100mm": int(len(cloud) - len(kept))}
    if len(kept) == 0:
        for mm in (3, 10, 100):
            result[f"coverage_{mm}mm_pct"] = 0.0
        result["rms_mm"] = float("nan")
        return result

    nearest, _ = cKDTree(kept).query(surface, distance_upper_bound=0.100)
    for mm in (3, 10, 100):
        result[f"coverage_{mm}mm_pct"] = float(np.mean(nearest <= mm / 1000.0) * 100)
    on_surface = d_cloud <= 0.100
    result["rms_mm"] = float(np.sqrt(np.mean(d_cloud[on_surface] ** 2)) * 1000)
    return result
