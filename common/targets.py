"""Where our reference spheres are.

The spheres are equipment we install and survey, so both the simulator (to
put them in the scene) and the planner (to know their surveyed centres) use
this same list. Their positions are built from the rules in the config.
"""
import numpy as np


def sphere_centres(cfg):
    t = cfg["targets"]
    pts = []
    # Inner wall faces are at x = +/-40 m and y = +/-36 m (clear floor 80 x 72 m).
    X, Y = 40.0, 36.0
    off = t["wall_rows"]["offset_from_wall_m"] + t["sphere_diameter_m"] / 2
    step = t["wall_rows"]["spacing_m"]
    for z in t["wall_rows"]["heights_m"]:
        for x in np.arange(-X + step / 2, X, step):
            pts += [(x, -Y + off, z), (x, Y - off, z)]
        for y in np.arange(-Y + step / 2, Y, step):
            pts += [(-X + off, y, z), (X - off, y, z)]
    rail = t["rail_rows"]["rail_line"]
    step = t["rail_rows"]["spacing_m"]
    for z in t["rail_rows"]["centre_heights_m"]:
        for x in np.arange(-rail["x"] + step / 2, rail["x"], step):
            pts += [(x, -rail["y"], z), (x, rail["y"], z)]
        for y in np.arange(-rail["y"] + step / 2, rail["y"], step):
            pts += [(-rail["x"], y, z), (rail["x"], y, z)]
    return np.array(pts, dtype=float)
