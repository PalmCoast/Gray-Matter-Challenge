"""Make a small stand-in test part (about 1.2 m), to test the small end of the size range.

Only for testing. Run once:  python tools/make_standin_part.py
Writes data/standin_part.stl. (Needs the manifold3d package for the union.)
"""
import trimesh

base = trimesh.creation.box([1.2, 0.6, 0.08])
base.apply_translation([0, 0, 0.04])
web = trimesh.creation.box([1.2, 0.08, 0.5])
web.apply_translation([0, 0, 0.33])
boss = trimesh.creation.cylinder(radius=0.18, height=0.35, sections=48)
boss.apply_translation([0.35, 0.18, 0.255])
part = trimesh.boolean.union([base, web, boss], engine="manifold")
part.export("data/standin_part.stl")
print("faces", len(part.faces), "area m2", round(part.area, 3), "bounds", part.bounds.tolist())
