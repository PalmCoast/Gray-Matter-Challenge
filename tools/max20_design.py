"""Pick low wall-mounted scanner spots for the max20 comparison layout.

General rule, no object involved: the faces of a part that point at a nearby
wall can only be seen from a scanner on the wall side of the part, and robots
cannot fit in a 1-2 m gap. So we look at the floor band 1-3 m from every wall
and score, for each candidate wall spot (every 4 m along all walls, centre
2.5 m high, 0.35 m off the wall), how many band cells get their wall-facing
side seen from within 12 m with a clear line of sight. Greedy pick of N spots.

    python tools/max20_design.py 3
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

H, OFF, RMAX = 2.5, 0.35, 12.0


def main(n_pick=3):
    cfg = load_config()
    h = trimesh.load(repo_path(cfg["hangar_stl"]))
    scene = o3d.t.geometry.RaycastingScene()
    add_mesh(scene, h.vertices, h.faces)
    # floor band 1-3 m from walls, with the wall normal(s) each cell faces
    cells, normals = [], []
    for x in np.arange(-39.0, 39.01, 0.5):
        for y in np.arange(-35.0, 35.01, 0.5):
            for n, gap in (((-1, 0), x + 40), ((1, 0), 40 - x), ((0, -1), y + 36), ((0, 1), 36 - y)):
                if 1.0 <= gap <= 3.0:
                    cells.append((x, y, 0.3)); normals.append((n[0], n[1], 0.0))
    P, N = np.array(cells), np.array(normals)
    # candidates on the walls
    cand = []
    for s in np.arange(-38.0, 38.01, 4.0):
        cand += [(s, 36 - OFF), (s, -36 + OFF)]
    for s in np.arange(-34.0, 34.01, 4.0):
        cand += [(40 - OFF, s), (-40 + OFF, s)]
    C = np.array([(x, y, H) for x, y in cand])
    # drop spots inside structure (stair tower, columns): need 0.3 m free all round
    dirs = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
    ok = []
    for c in C:
        rays = np.hstack([np.repeat(c[None], 6, 0), dirs]).astype(np.float32)
        t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        ok.append(t.min() > 0.3)
    C = C[np.array(ok)]
    seen = np.zeros((len(C), len(P)), bool)
    for i, c in enumerate(C):
        v = c - P
        d = np.linalg.norm(v, axis=1)
        u = v / d[:, None]
        good = (d < RMAX) & ((u * N).sum(1) > 0.3)
        el = np.degrees(np.arcsin(-u[:, 2]))          # elevation seen from the scanner
        good &= el >= cfg["scanner_models"]["RTC360"]["elevation_upright_deg"][0]
        idx = np.nonzero(good)[0]
        if len(idx):
            rays = np.hstack([np.repeat(c[None], len(idx), 0), -u[idx]]).astype(np.float32)
            t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            seen[i, idx] = t > d[idx] - 0.05
    picked, have = [], np.zeros(len(P), bool)
    for _ in range(n_pick):
        gain = (seen & ~have).sum(1)
        k = int(np.argmax(gain))
        picked.append(C[k]); have |= seen[k]
        print("pick %-18s  new band cells %5d  band covered %.1f %%" % (np.round(C[k], 2).tolist(), gain[k], 100 * have.mean()))
    return picked


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 3)
