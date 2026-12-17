"""Build a mid-size stand-in object (about 8 m long): a small jet-like shape.

Used only to test that the system is general across sizes (1 m part, 8 m
object, 68 m 787). It is a test object for the simulator, NOT given to the
planner. Body on three gear legs, low wings, a tail fin and tailplane, and a
landing-gear-like box under the body, so it has undersides, thin parts and
overhangs like a real aircraft.

    python tools/make_midsize_standin.py      -> data/midsize_standin.stl
"""
import os
import numpy as np
import trimesh
import manifold3d as m3d

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def box(sx, sy, sz, x, y, z):
    return m3d.Manifold.cube([sx, sy, sz], center=True).translate([x, y, z])


def cyl_x(length, r, x, y, z, r2=None):
    c = m3d.Manifold.cylinder(length, r, r if r2 is None else r2, 48, center=True)
    return c.rotate([0, 90, 0]).translate([x, y, z])


body = cyl_x(6.0, 0.65, 0, 0, 1.9) + cyl_x(1.2, 0.65, 3.6, 0, 1.9, 0.15) + cyl_x(1.0, 0.65, -3.5, 0, 2.0, 0.3)
wings = box(1.6, 7.2, 0.18, 0.3, 0, 1.45)
fin = box(1.1, 0.14, 1.6, -3.4, 0, 3.1)
tailplane = box(0.8, 2.6, 0.12, -3.6, 0, 3.75)
legs = box(0.16, 0.16, 1.3, 2.4, 0, 0.65) + box(0.16, 0.16, 1.0, -0.4, 1.4, 0.5) + box(0.16, 0.16, 1.0, -0.4, -1.4, 0.5)
wheels = sum([m3d.Manifold.cylinder(0.22, 0.25, 0.25, 32, center=True).rotate([90, 0, 0]).translate([x, y, 0.25])
              for x, y in [(2.4, 0), (-0.4, 1.4), (-0.4, -1.4)]], m3d.Manifold())
pod = box(1.4, 0.7, 0.5, 0.0, 0, 1.15)
shape = body + wings + fin + tailplane + legs + wheels + pod
mesh = shape.to_mesh()
t = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=True)
t.apply_translation([0, 0, -t.bounds[0, 2]])
out = os.path.join(ROOT, "data", "midsize_standin.stl")
t.export(out)
print(out, "extent", np.round(t.extents, 2), "area", round(t.area, 1), "watertight", t.is_watertight)
