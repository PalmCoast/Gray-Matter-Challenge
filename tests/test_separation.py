"""Check that planner/ never reaches into the simulator or the true object.

The challenge disqualifies a pipeline that reads the object's model or uses
ground truth while planning. This test reads the planner's source code (it does
not run it) and looks for imports or file reads that would cross that line.
"""
import ast
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANNER = os.path.join(ROOT, "planner")

FORBIDDEN_MODULES = ("sim", "eval")
# Mesh file names in quotes (object model formats; .ply is our own scan output), e.g. "something.stl", plus names of simulator internals.
MESH_FILE = re.compile(r"""['"][^'"]*\.(stl|obj|glb|gltf)['"]""", re.IGNORECASE)
FORBIDDEN_NAMES = ("make_aircraft", "ground_truth", "true_mesh", "Simulator")


def planner_files():
    return [os.path.join(PLANNER, f) for f in sorted(os.listdir(PLANNER)) if f.endswith(".py")]


def test_planner_does_not_import_sim_or_eval():
    for path in planner_files():
        tree = ast.parse(open(path, encoding="utf-8-sig").read())
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            for name in names:
                assert name.split(".")[0] not in FORBIDDEN_MODULES, \
                    f"{os.path.basename(path)} imports {name}"


def test_planner_does_not_load_mesh_files_or_sim_internals():
    for path in planner_files():
        text = open(path, encoding="utf-8-sig").read()
        assert not MESH_FILE.search(text), f"{os.path.basename(path)} names a mesh file"
        for word in FORBIDDEN_NAMES:
            assert word not in text, f"{os.path.basename(path)} mentions '{word}'"


def test_importing_planner_does_not_load_sim():
    for mod in list(sys.modules):
        if mod.split(".")[0] in FORBIDDEN_MODULES:
            del sys.modules[mod]
    sys.path.insert(0, ROOT)
    import planner.pipeline  # noqa: F401
    loaded = [m for m in sys.modules if m.split(".")[0] in FORBIDDEN_MODULES]
    assert not loaded, f"planner pulled in {loaded}"
