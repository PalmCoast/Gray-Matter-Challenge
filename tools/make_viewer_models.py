"""Prepare the product models used by the replay viewer (Rule 16).

* MiR250: the real MiR250 base mesh from the DFKI-NI/mir_robot ROS package
  (mir_description/meshes/visual/mir_250_base.stl, BSD-3-Clause, (c) Martin
  Guenther / DFKI GmbH and contributors). Downloaded with curl from GitHub and
  decimated here so the viewer stays light. Licence text: assets/models/LICENSE-mir_robot.txt
* Leica RTC360: no freely licensed mesh we can download without signing in
  (the Sketchfab model needs an account; TurboSquid/3dmodels.org are paid).
  So we model it ourselves from the datasheet: 120 x 240 x 230 mm, two side
  housings, a rotating mirror drum between them, a carry handle on top and a
  round base. Our own work, same licence as this repo.

    python tools/make_viewer_models.py /path/to/mir_250_base.stl
"""
import os
import sys
import numpy as np
import open3d as o3d
import trimesh
import manifold3d as m3d

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "assets", "models")


def mir250(src):
    m = o3d.io.read_triangle_mesh(src)
    m = m.simplify_quadric_decimation(6000)
    m.compute_triangle_normals()
    o3d.io.write_triangle_mesh(os.path.join(OUT, "mir250_base_dfki.stl"), m)
    print("MiR250", len(m.triangles), "triangles")


def rtc360():
    """RTC360 in metres, origin at the scanner's optical centre, z up."""
    def box(sx, sy, sz, x, y, z, r=0.0):
        return m3d.Manifold.cube([sx, sy, sz], center=True).translate([x, y, z])
    oc = 0.135                                     # optical centre height above the base
    base = m3d.Manifold.cylinder(0.025, 0.07, 0.07, 48, center=True).translate([0, 0, 0.0125])
    left = box(0.12, 0.035, 0.20, 0, 0.1025, 0.125)
    right = box(0.12, 0.035, 0.20, 0, -0.1025, 0.125)
    bottom = box(0.12, 0.24, 0.04, 0, 0, 0.045)
    drum = m3d.Manifold.cylinder(0.17, 0.055, 0.055, 48, center=True).rotate([90, 0, 0]).translate([0, 0, oc])
    window = m3d.Manifold.cylinder(0.12, 0.05, 0.05, 48, center=True).rotate([90, 0, 0]).translate([0.012, 0, oc])
    handle = (box(0.03, 0.24, 0.025, 0, 0, 0.2175) + box(0.03, 0.02, 0.02, 0, 0.09, 0.2)
              + box(0.03, 0.02, 0.02, 0, -0.09, 0.2))
    s = base + left + right + bottom + drum + window + handle
    mesh = s.to_mesh()
    t = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))
    t.apply_translation([0, 0, -oc])
    t.export(os.path.join(OUT, "rtc360_from_datasheet.stl"))
    print("RTC360", len(t.faces), "triangles, extent", np.round(t.extents, 3))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    if len(sys.argv) > 1:
        mir250(sys.argv[1])
    rtc360()
