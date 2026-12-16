"""The known empty hangar, as the planner is allowed to know it.

In the real challenge the hangar model is given. Here the planner rebuilds the
same plain box from the dimensions in config/sensors.yaml. It knows nothing
about what is parked inside.
"""
import numpy as np
import open3d as o3d


def hangar_box(cfg):
    h = cfg["hangar"]
    box = o3d.geometry.TriangleMesh.create_box(h["length_x"], h["width_y"], h["height_z"])
    box.translate([-h["length_x"] / 2, -h["width_y"] / 2, 0.0])
    return box


class HangarMap:
    def __init__(self, cfg, n_reference_points=400_000):
        self.mesh = hangar_box(cfg)
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.mesh))

        # A point cloud of the empty hangar, used as the fixed reference for ICP.
        o3d.utility.random.seed(7)
        ref = self.mesh.sample_points_uniformly(n_reference_points).voxel_down_sample(0.05)
        ref.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
        self.reference = ref

    def distance_to_hangar(self, points):
        """How far each point is from the nearest hangar surface (metres)."""
        pts = o3d.core.Tensor(np.asarray(points, dtype=np.float32))
        return self.scene.compute_distance(pts).numpy()

    def expected_range(self, origin, dirs_world):
        """Distance each beam WOULD travel in the empty hangar."""
        rays = np.hstack([np.tile(origin, (len(dirs_world), 1)), dirs_world]).astype(np.float32)
        return self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
