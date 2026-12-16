"""Toy scene: a box hangar with a simple 'aircraft' built from primitives.

SIMULATOR ONLY. The aircraft here stands in for the hidden object in the real
challenge. The planner must never import this file (tests/test_separation.py
checks that).
"""
import numpy as np
import open3d as o3d


def make_hangar(cfg):
    """A closed box. Rays fired from inside hit the inside of the walls, floor and roof."""
    h = cfg["hangar"]
    box = o3d.geometry.TriangleMesh.create_box(h["length_x"], h["width_y"], h["height_z"])
    box.translate([-h["length_x"] / 2, -h["width_y"] / 2, 0.0])
    return box


def _box(size_xyz, centre_xyz):
    b = o3d.geometry.TriangleMesh.create_box(*size_xyz)
    b.translate(np.array(centre_xyz) - np.array(size_xyz) / 2)
    return b


def make_aircraft():
    """A toy aircraft: round fuselage along X, flat wings, and a tail.

    Roughly 6 m long and 5.5 m across the wings: small on purpose so the
    practice run stays quick even with points only 2 mm apart.
    """
    # Fuselage: a cylinder. Open3D builds cylinders standing up (along Z),
    # so we tip it over to lie along X, then lift it so it rests on the floor.
    fuselage = o3d.geometry.TriangleMesh.create_cylinder(radius=0.55, height=6.0, resolution=96)
    fuselage.rotate(fuselage.get_rotation_matrix_from_xyz([0, np.pi / 2, 0]), center=[0, 0, 0])
    fuselage.translate([0, 0, 0.55])

    wings = _box(size_xyz=[1.1, 5.5, 0.12], centre_xyz=[-0.25, 0, 0.7])      # main wings
    tailplane = _box(size_xyz=[0.6, 2.0, 0.09], centre_xyz=[2.6, 0, 0.95])    # horizontal tail
    fin = _box(size_xyz=[0.7, 0.09, 1.2], centre_xyz=[2.6, 0, 1.55])          # vertical tail

    aircraft = fuselage + wings + tailplane + fin
    aircraft.compute_vertex_normals()
    return aircraft


class Simulator:
    """Holds the true scene and answers scan requests. The planner never sees this object."""

    def __init__(self, cfg):
        self.hangar = make_hangar(cfg)
        self.aircraft = make_aircraft()
        # A ray-casting scene is Open3D's fast "what does this ray hit first?" structure.
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.hangar))
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.aircraft))
