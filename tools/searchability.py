"""How reliably can each scanner layout SEARCH the whole floor?

For every 0.5 m floor cell we put an imaginary 0.3 m cube (top at 0.3 m) and ask,
for each static scanner (catwalk units + parked crane scanner) in the layout:
  * is the cube outside the scanner's 60 degree blind cone, inside 45 m,
  * is the line of sight clear of hangar structure (catwalk decks, stair tower, crane),
  * how many survey beams (low setting, 12 mm @ 10 m) would land on its top + one side.
A cell is "found" if at least one scanner puts >= 20 beams on it, and "found twice"
if two scanners do (a second view guards against a lucky miss or a shadow).
Uses only the hangar STL and the config - no object.

    python tools/searchability.py
"""
import os
import sys

import numpy as np
import open3d as o3d
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from common.config import load_config, repo_path    # noqa: E402
from common.o3dutil import add_mesh                 # noqa: E402


def main():
    cfg = load_config()
    h = trimesh.load(repo_path(cfg["hangar_stl"]))
    scene = o3d.t.geometry.RaycastingScene()
    add_mesh(scene, h.vertices, h.faces)
    sc = cfg["scanner_models"]["RTC360"]
    step = np.deg2rad(sc["resolution_settings"]["low"]["step_deg"])
    xs, ys = np.arange(-38.75, 38.76, 0.5), np.arange(-34.75, 34.76, 0.5)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    P = np.stack([X.ravel(), Y.ravel(), np.full(X.size, 0.3)], 1)
    units = {u["id"]: (np.array(u["xyz"], float), u["mount"]) for u in cfg["fixed_scanners"]["units"]}
    bx, ty = cfg["crane_scanner"]["units"][0]["park_xy"]          # crane parked
    for u in cfg["crane_scanner"]["units"]:
        if u.get("carrier", "trolley") == "bridge":
            xy = (bx + u.get("offset_x", 0.0), u["y"])
        else:
            xy = (bx + u.get("offset_x", 0.0), ty + u.get("offset_y", 0.0))
        units[u["id"]] = (np.array([*xy, u["z"]], float), u["mount"])
    rows = []
    for name, lay in cfg["layouts"].items():
        hits = []
        for sid in lay["fixed"] + lay.get("crane", []):
            s, mount = units[sid]
            v = P - s
            d = np.linalg.norm(v, axis=1)
            el = np.degrees(np.arcsin(v[:, 2] / d))
            lim = sc["elevation_upright_deg"] if mount == "upright" else sc["elevation_inverted_deg"]
            ok = (el >= lim[0]) & (el <= lim[1]) & (d < 45.0)
            rays = np.hstack([np.repeat(s[None], len(P), 0), v / d[:, None]]).astype(np.float32)
            t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            ok &= t > d - 0.05                                  # nothing of the hangar in the way
            cos_top = np.abs(v[:, 2]) / d
            cos_side = np.sqrt(1 - cos_top ** 2)
            area = 0.09 * cos_top + 0.09 * cos_side             # 0.3 m cube: top + one side, as seen
            hits.append(np.where(ok, area / (d * step) ** 2, 0.0))
        H = np.array(hits)
        once = (H >= 20).sum(0) >= 1
        twice = (H >= 20).sum(0) >= 2
        n = len(lay["fixed"]) + len(lay.get("crane", [])) + len(lay["mobile"])
        rows.append((name, n, 100 * once.mean(), 100 * twice.mean()))
        print("%-7s %2d RTC360  floor found by >=1 static scanner %.1f %%   by >=2 %.1f %%" % rows[-1])
    return rows


if __name__ == "__main__":
    main()
