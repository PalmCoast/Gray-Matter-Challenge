"""Rule 7 / Rule 12 guard: the planner must never see the object STL.

Two kinds of checks:
  1. Reading the source: planner/ and common/ never import sim/ or eval/,
     and the planner never calls the eval-only parts of the ScanAPI.
  2. A real (tiny) run: while the planner works, every way of opening a file
     is watched. If the object STL path is opened even once, the test fails.
"""
import ast
import builtins
import os
import re
import sys

import numpy as np
import open3d as o3d
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def _py_files(folder):
    d = os.path.join(ROOT, folder)
    return [os.path.join(d, f) for f in sorted(os.listdir(d)) if f.endswith(".py")]


def test_planner_and_common_never_import_sim_or_eval():
    for path in _py_files("planner") + _py_files("common"):
        tree = ast.parse(open(path, encoding="utf-8").read())
        for node in ast.walk(tree):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else \
                    [node.module] if isinstance(node, ast.ImportFrom) and node.module else []
            for n in names:
                assert n.split(".")[0] not in ("sim", "eval"), f"{path} imports {n}"


ALLOWED_API = {"capture", "rays", "drive", "list_sensors", "battery_hours_left",
               "set_localisation", "charge", "clock", "move_crane", "crane_pose_reported"}


def test_planner_only_uses_the_hardware_part_of_the_api():
    for path in _py_files("planner"):
        text = open(path, encoding="utf-8").read()
        assert "eval_" not in text, f"{path} mentions an eval-only API call"
        for m in re.finditer(r"api\.(\w+)", text):
            assert m.group(1) in ALLOWED_API, f"{path} uses api.{m.group(1)}"
        assert "object_stl" not in text and ".stl" not in text.lower().replace("hangar_stl", ""), \
            f"{path} refers to an STL other than the hangar"


def test_planner_never_opens_the_object_file(tmp_path):
    from common.config import load_config, repo_path
    from sim.world import SimWorld
    from sim.api import ScanAPI
    from planner.pipeline import Planner

    cfg = load_config()
    hangar = repo_path(cfg["hangar_stl"])
    obj = os.path.join(ROOT, "data", "standin_part.stl")
    world = SimWorld(hangar, obj, cfg, placement="as_is", seed=0)   # simulator may open it
    api = ScanAPI(world, cfg, seed=0)

    opened = []
    real_open, real_tm, real_o3d = builtins.open, trimesh.load, o3d.io.read_triangle_mesh

    def watch(fn):
        def inner(path, *a, **k):
            opened.append(os.path.abspath(str(path)))
            return fn(path, *a, **k)
        return inner

    builtins.open, trimesh.load, o3d.io.read_triangle_mesh = watch(real_open), watch(real_tm), watch(real_o3d)
    try:
        planner = Planner(hangar, cfg, "test", api, str(tmp_path / "work"), log=lambda *a: None)
        planner.run()
    finally:
        builtins.open, trimesh.load, o3d.io.read_triangle_mesh = real_open, real_tm, real_o3d
    assert os.path.abspath(obj) not in opened, "planner opened the object STL!"
    assert os.path.abspath(hangar) in opened, "planner should have read the hangar STL"
