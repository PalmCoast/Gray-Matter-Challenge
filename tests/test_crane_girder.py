"""The crane bridge girder moves with the crane, and hitting the object with it counts as a collision."""
import os
import sys

import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from common.config import load_config, repo_path   # noqa: E402
from sim.world import SimWorld                    # noqa: E402
from sim.api import ScanAPI                       # noqa: E402


def _setup(tmp_path, height):
    cfg = load_config()
    cfg["active_layout"] = "lean7m"
    box = trimesh.creation.box([1.0, 1.0, height])
    p = os.path.join(str(tmp_path), "tall_box.stl")
    box.export(p)
    world = SimWorld(repo_path(cfg["hangar_stl"]), p, cfg, placement="at:-25.0,0.0", seed=0)
    return cfg, world, ScanAPI(world, cfg, seed=0)


def test_girder_moves_in_the_sim(tmp_path):
    cfg, world, api = _setup(tmp_path, 2.0)
    park = api.crane_history[0][2]
    # one of the two bridge beams runs 1 m west of the parking line
    up = np.array([[park - 1.0, 3.0, 10.0, 0, 0, 1], [park - 11.0, 3.0, 10.0, 0, 0, 1]], np.float32)
    world.set_crane_x(park)
    at_park = world.cast(up)
    world.set_crane_x(park - 10.0)
    moved = world.cast(up)
    assert at_park[0] < moved[0] - 0.5          # girder no longer above its parking spot
    assert moved[1] < at_park[1] - 0.5          # ... and now above the new spot


def test_girder_hitting_the_object_is_a_collision(tmp_path):
    cfg, world, api = _setup(tmp_path, 21.6)    # a 21.6 m post reaches the bridge beams (underside ~21.5 m)
    crane = [k for k, v in api.sensors.items() if v["kind"] == "crane"][0]
    api.move_crane(crane, -32.0, 0.0)
    kinds = [c for c in api.collisions if "CRANE_BRIDGE" in str(c)]
    assert kinds, "girder sweep over a tall object was not flagged"
    assert api.checks["girder_vs_object"] > 0
