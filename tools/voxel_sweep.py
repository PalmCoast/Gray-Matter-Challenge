"""How much 3 mm coverage do we lose when the merge voxel gets bigger?

Re-merges the raw tiles of one finished run (run it with --keep-raw) at
several voxel sizes / methods, scores each against the true mesh (EVALUATION
ONLY - this tool is for choosing a setting, not part of the planner), and
reports points, PLY size and zip size.

    python tools/voxel_sweep.py out/b787 data/b787_10.stl 1.5 2.0 2.5
"""
import glob
import json
import os
import sys
import tempfile
import time

import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from planner.cloud_store import TiledCloudStore   # noqa: E402
from eval.score import score                      # noqa: E402


def main(run_dir, stl, voxels_mm, methods=("mean",)):
    mesh = trimesh.load(stl)
    store = TiledCloudStore.__new__(TiledCloudStore)   # re-open existing tiles, do not wipe them
    store.dir = os.path.join(run_dir, "work", "tiles")
    rows = []
    for method in methods:
        for v in voxels_mm:
            t = time.time()
            merged = store.merge(v / 1000.0, method, keep_raw=True)
            t_merge = time.time() - t
            with tempfile.TemporaryDirectory(dir=run_dir) as td:
                ply = os.path.join(td, "scan.ply")
                n = TiledCloudStore.write_ply(merged, ply)
                ply_mb = os.path.getsize(ply) / 1e6
                zip_mb = TiledCloudStore.zip_file(ply, os.path.join(td, "scan.zip")) / 1e6
            s = score(mesh, merged)
            rows.append(dict(voxel_mm=v, method=method, points=n, ply_mb=round(ply_mb, 1), zip_mb=round(zip_mb, 1),
                             merge_s=round(t_merge, 1), **{k: s[k] for k in ("coverage_3mm_pct", "coverage_10mm_pct",
                                                                          "coverage_100mm_pct", "rms_mm")}))
            print(json.dumps(rows[-1]), flush=True)
            for f in merged:
                os.remove(f)
    with open(os.path.join(run_dir, "voxel_sweep.json"), "w") as f:
        json.dump(rows, f, indent=2)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], [float(x) for x in sys.argv[3:]] or [1.5, 2.0, 2.5])
