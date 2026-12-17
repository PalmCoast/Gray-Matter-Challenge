"""The map: the hangar STL, which the rules allow the planner to read.

Used for three things:
  1. ICP: a point cloud of the hangar surfaces to line scans up against.
  2. "Is this return part of the hangar?" - distance from a point to the hangar.
  3. Line-of-sight checks (is a reference sphere hidden behind a wall or beam?).
"""
import numpy as np
import open3d as o3d

from common.o3dutil import add_mesh
from scipy.spatial import cKDTree

from common.targets import sphere_centres


class HangarMap:
    def __init__(self, hangar_stl, cfg):
        mesh = o3d.io.read_triangle_mesh(hangar_stl)
        self.scene = o3d.t.geometry.RaycastingScene()
        add_mesh(self.scene, np.asarray(mesh.vertices), np.asarray(mesh.triangles))
        # Reference cloud for ICP: points spread over every hangar surface,
        # thinned to one per 20 cm, with surface directions (normals).
        o3d.utility.random.seed(3)
        ref = mesh.sample_points_uniformly(1_500_000).voxel_down_sample(0.20)
        ref.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.6, max_nn=30))
        self.reference = ref
        # Our surveyed reference spheres (equipment we installed).
        self.spheres = sphere_centres(cfg)
        self.sphere_r = cfg["targets"]["sphere_diameter_m"] / 2
        self.sphere_tree = cKDTree(self.spheres)

    def distance(self, pts):
        """Distance (m) from each point to the nearest hangar surface."""
        return self.scene.compute_distance(o3d.core.Tensor(np.asarray(pts, np.float32))).numpy()

    def first_hit(self, origin, targets):
        """How far a straight line from origin towards each target gets before hitting the hangar."""
        v = targets - origin
        d = np.linalg.norm(v, axis=1)
        rays = np.hstack([np.broadcast_to(origin, v.shape), v / d[:, None]]).astype(np.float32)
        return self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(), d

    def near_sphere(self, pts, margin=0.06):
        d, _ = self.sphere_tree.query(pts, k=1)
        return d < self.sphere_r + margin
