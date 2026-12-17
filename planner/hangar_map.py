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
from common import crane_geom


class HangarMap:
    def __init__(self, hangar_stl, cfg):
        full = o3d.io.read_triangle_mesh(hangar_stl)
        # The crane bridge moves; we know where (we command it), so the map moves it too.
        self.crane_park_x = crane_geom.park_x(cfg)
        self.sv, self.sf, self.cv, self.cf = crane_geom.split(np.asarray(full.vertices), np.asarray(full.triangles),
                                                              self.crane_park_x)
        self.crane_x = None
        self.set_crane_x(self.crane_park_x)
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(self.sv), o3d.utility.Vector3iVector(self.sf))
        # Reference cloud for ICP: points spread over every STATIC hangar surface,
        # thinned to one per 20 cm, with surface directions (normals).
        o3d.utility.random.seed(3)
        ref = mesh.sample_points_uniformly(1_500_000).voxel_down_sample(0.20)
        ref.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.6, max_nn=30))
        self.reference = ref
        # Our surveyed reference spheres (equipment we installed).
        self.spheres = sphere_centres(cfg)
        self.sphere_r = cfg["targets"]["sphere_diameter_m"] / 2
        self.sphere_tree = cKDTree(self.spheres)

    def set_crane_x(self, x):
        """Where the crane bridge was for the scan being processed."""
        if self.crane_x is not None and abs(x - self.crane_x) < 1e-3:
            return
        self.crane_x = float(x)
        self.scene = o3d.t.geometry.RaycastingScene()
        add_mesh(self.scene, self.sv, self.sf)
        if len(self.cf):
            add_mesh(self.scene, self.cv + np.array([x - self.crane_park_x, 0.0, 0.0]), self.cf)

    # --- fast "farther than X from the hangar?" test --------------------------
    # Exact point-to-mesh distance for hundreds of millions of points is the
    # single biggest cost of a 787 run. Most object points are metres away from
    # any hangar surface, so we first look them up in a coarse 25 cm grid of
    # distances (computed once from the static hangar, the crane excluded) and
    # only ask for the exact distance where the coarse value cannot decide.
    GRID = 0.25
    GRID_Z_MAX = 18.5                  # above this the moving crane is near: always exact

    def _build_grid(self):
        g = self.GRID
        self._g0 = np.array([-41.0, -37.0, -1.0])
        n = np.ceil((np.array([41.0, 37.0, self.GRID_Z_MAX + 0.5]) - self._g0) / g).astype(int)
        st = o3d.t.geometry.RaycastingScene()
        add_mesh(st, self.sv, self.sf)
        X, Y = np.meshgrid(np.arange(n[0]), np.arange(n[1]), indexing="ij")
        lb = np.empty(n, np.float32)
        for kz in range(n[2]):                 # one z layer at a time (bounded memory)
            c = np.stack([self._g0[0] + (X.ravel() + 0.5) * g, self._g0[1] + (Y.ravel() + 0.5) * g,
                          np.full(X.size, self._g0[2] + (kz + 0.5) * g)], 1).astype(np.float32)
            d = st.compute_distance(o3d.core.Tensor(c)).numpy()
            # lower bound for any point in the cell: centre distance minus half the cell diagonal
            lb[:, :, kz] = (d - g * np.sqrt(3) / 2).reshape(n[0], n[1])
        self._grid_lb, self._gn = lb, n

    def farther_than(self, pts, thr):
        """Boolean: is each point more than thr (m) from every hangar surface?"""
        pts = np.asarray(pts, np.float32)
        if not hasattr(self, "_grid_lb"):
            self._build_grid()
        out = np.zeros(len(pts), bool)
        if len(pts) == 0:
            return out
        k = np.floor((pts - self._g0) / self.GRID).astype(np.int64)
        inside = (k >= 0).all(1) & (k < self._gn).all(1) & (pts[:, 2] < self.GRID_Z_MAX)
        lb = np.full(len(pts), -1.0, np.float32)
        ki = k[inside]
        lb[inside] = self._grid_lb[ki[:, 0], ki[:, 1], ki[:, 2]]
        sure = lb > thr
        out[sure] = True
        unsure = ~sure
        if unsure.any():
            out[unsure] = self.distance(pts[unsure]) > thr
        return out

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
        """Is each point on (or right next to) one of our reference spheres? Spheres
        sit on the walls and rails, so a quick box test skips the k-d tree for
        almost every object point."""
        pts = np.asarray(pts)
        out = np.zeros(len(pts), bool)
        if len(pts) == 0:
            return out
        r = self.sphere_r + margin
        lo, hi = self.spheres.min(0) - r, self.spheres.max(0) + r
        # spheres are within ~1 m of the walls: anything well inside the floor area is far from all of them
        inner = (np.abs(pts[:, 0]) < 38.0 - r) & (np.abs(pts[:, 1]) < 34.0 - r)
        cand = ~inner & (pts >= lo).all(1) & (pts <= hi).all(1)
        if cand.any():
            d, _ = self.sphere_tree.query(pts[cand], k=1, workers=-1)
            out[cand] = d < r
        return out
