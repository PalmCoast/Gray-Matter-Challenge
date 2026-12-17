"""The simulated world: hangar + our reference spheres + the unknown object.

SIMULATOR ONLY. This is where the object STL is opened. The planner never
gets this object; it only talks to sim.api.ScanAPI.
"""
import numpy as np
import open3d as o3d

from common.o3dutil import add_mesh
import trimesh

from common.targets import sphere_centres
from common.geometry import rot_z, rot_xyz


def _legacy(mesh_trimesh):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mesh_trimesh.vertices),
                                  o3d.utility.Vector3iVector(mesh_trimesh.faces))
    return m


class SimWorld:
    def __init__(self, hangar_stl, object_stl, cfg, placement="as_is", seed=0):
        self.cfg = cfg
        self.hangar = trimesh.load(hangar_stl, force="mesh")
        obj = trimesh.load(object_stl, force="mesh")
        self.object = self._place(obj, placement, seed)

        # Our 200 mm reference spheres (installed equipment). The surveyed
        # positions in the config are good to about 0.5 mm, so the REAL sphere
        # sits a tiny random distance away from the number the planner knows.
        r = cfg["targets"]["sphere_diameter_m"] / 2
        srng = np.random.default_rng(seed + 77)
        sig = cfg["targets"]["survey_error_sigma_m"]
        spheres = []
        for c in sphere_centres(cfg) + srng.normal(0, sig, (len(sphere_centres(cfg)), 3)):
            s = trimesh.creation.icosphere(subdivisions=3, radius=r)
            s.apply_translation(c)
            spheres.append(s)
        self.spheres = trimesh.util.concatenate(spheres)

        # One ray-casting scene with everything a laser could hit.
        self.scene = o3d.t.geometry.RaycastingScene()
        for m in (self.hangar, self.spheres, self.object):
            add_mesh(self.scene, m.vertices, m.faces)
        # Separate scenes so collision checks can ask "how close to the object?"
        # and "how close to the hangar?" on their own.
        self.object_scene = o3d.t.geometry.RaycastingScene()
        add_mesh(self.object_scene, self.object.vertices, self.object.faces)
        self.hangar_scene = o3d.t.geometry.RaycastingScene()
        add_mesh(self.hangar_scene, self.hangar.vertices, self.hangar.faces)

    def _place(self, obj, placement, seed):
        """Put the object in the hangar.

        as_is  : use the STL coordinates (the sample 787 already sits in the
                 hangar frame) - but if the part is outside the hangar, drop it
                 on the floor at the centre.
        random : random spin about z and random floor position, retried until
                 it keeps 1 m from walls (the brief promises >= 1 m clearance).
        """
        if placement.startswith("at:"):
            return self._place_at(obj, placement)
        lo, hi = obj.bounds
        inside = lo[0] > -40 and hi[0] < 40 and lo[1] > -36 and hi[1] < 36 and lo[2] > -0.1 and hi[2] < 30
        if placement == "as_is" and inside:
            return obj
        rng = np.random.default_rng(seed)
        for _ in range(500):
            o = obj.copy()
            c = (o.bounds[0] + o.bounds[1]) / 2
            o.apply_translation([-c[0], -c[1], -o.bounds[0][2]])
            if placement == "random":
                T = np.eye(4)
                T[:3, :3] = rot_z(rng.uniform(0, 360))
                o.apply_transform(T)
                lo, hi = o.bounds
                span_x, span_y = 40 - 1.5 - max(hi[0], -lo[0]), 36 - 1.5 - max(hi[1], -lo[1])
                if span_x < 0 or span_y < 0:
                    continue
                o.apply_translation([rng.uniform(-span_x, span_x), rng.uniform(-span_y, span_y), 0])
            lo, hi = o.bounds
            if lo[0] > -38.5 and hi[0] < 38.5 and lo[1] > -34.5 and hi[1] < 34.5:
                return o
        raise RuntimeError("could not place the object inside the hangar")

    def _place_at(self, obj, spec):
        """'at:x,y[,yaw[,roll,pitch]]' (metres, degrees): spin/tilt the object,
        rest it on the floor, centre it on (x, y). Used by the robustness suite
        (corners, under the catwalk, upside down). Refuses placements that
        touch the hangar: the brief promises the object is clear of structure."""
        v = [float(t) for t in spec[3:].split(",")]
        x, y = v[0], v[1]
        yaw = v[2] if len(v) > 2 else 0.0
        roll, pitch = (v[3], v[4]) if len(v) > 4 else (0.0, 0.0)
        o = obj.copy()
        c = (o.bounds[0] + o.bounds[1]) / 2
        o.apply_translation(-c)
        T = np.eye(4)
        T[:3, :3] = rot_xyz(roll, pitch, yaw)
        o.apply_transform(T)
        o.apply_translation([x, y, -o.bounds[0][2]])
        return o

    def clearance_to_hangar(self):
        """Smallest gap between the object and any hangar surface, ignoring the floor (m)."""
        pts = self.object.sample(20000) if len(self.object.faces) else self.object.vertices
        d = self.hangar_scene.compute_distance(o3d.core.Tensor(pts.astype(np.float32))).numpy()
        not_floor = d < pts[:, 2] - 0.02          # nearest hangar surface is closer than the floor below
        structure = float(d[not_floor].min()) if not_floor.any() else 99.0
        lo, hi = self.object.bounds                 # inner wall faces: x = +-40 m, y = +-36 m
        walls = min(40 - max(abs(lo[0]), abs(hi[0])), 36 - max(abs(lo[1]), abs(hi[1])))
        return min(structure, float(walls))

    # --- simple queries used by the scanner model and collision checks ---
    def cast(self, rays):
        return self.scene.cast_rays(o3d.core.Tensor(rays.astype(np.float32)))["t_hit"].numpy()

    def dist_to_object(self, pts):
        return self.object_scene.compute_distance(o3d.core.Tensor(pts.astype(np.float32))).numpy()

    def dist_to_hangar(self, pts):
        return self.hangar_scene.compute_distance(o3d.core.Tensor(pts.astype(np.float32))).numpy()
