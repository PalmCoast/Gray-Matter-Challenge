"""Run the whole thing locally: simulator + autonomy + (separately) scoring.

    python run_pipeline.py --object data/b787_10.stl
    python run_pipeline.py --object data/standin_part.stl --placement random --seed 3

Outputs in out/: scan.ply (the deliverable), run_log.json (collisions, poses,
timing, scores). The hangar STL comes from config/system.yaml unless given.

Separation of duties, visible right here:
  * SimWorld + ScanAPI get BOTH STL paths (they are the simulator).
  * Planner gets ONLY the hangar STL path and the ScanAPI.
  * After the planner has finished, eval/ compares against the truth.
"""
import argparse
import json
import os
import time
import numpy as np

from common.config import load_config, repo_path, ROOT
from common.geometry import pose_error


def main(argv=None, log=print):
    ap = argparse.ArgumentParser()
    ap.add_argument("--object", required=True, help="object STL (simulator and scoring only)")
    ap.add_argument("--hangar", default=None, help="hangar STL (default from config)")
    ap.add_argument("--mode", default="practice", choices=["practice", "full", "test"])
    ap.add_argument("--placement", default="as_is", choices=["as_is", "random"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(ROOT, "out"))
    ap.add_argument("--no-score", action="store_true")
    a = ap.parse_args(argv)

    cfg = load_config()
    hangar = a.hangar or repo_path(cfg["hangar_stl"])
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()

    # ---- simulator side (knows the object) ----
    from sim.world import SimWorld
    from sim.api import ScanAPI
    world = SimWorld(hangar, a.object, cfg, placement=a.placement, seed=a.seed)
    api = ScanAPI(world, cfg, seed=a.seed)

    # ---- autonomy side (hangar STL + API only) ----
    from planner.pipeline import Planner
    planner = Planner(hangar, cfg, a.mode, api, os.path.join(a.out, "work"), log=log)
    result = planner.run()
    ply = os.path.join(a.out, "scan.ply")
    n_pts = planner.store.write_ply(result["merged_files"], ply, planner.sensor_names)

    # ---- evaluation only (after the planner is done) ----
    pose_rows = []
    for c in planner.captures:
        mm, deg = pose_error(c["T_est"], api.eval_true_pose(c["capture"]))
        pose_rows.append(dict(sensor=c["sensor"], setting=c["setting"], method=c["method"],
                              spheres=c["spheres_used"], err_mm=round(mm, 3), err_deg=round(deg, 5)))
    fine_rows = [p for p in pose_rows if p["setting"] != cfg["modes"][a.mode]["survey_setting"]]
    errs = np.array([p["err_mm"] for p in fine_rows]) if fine_rows else np.zeros(1)
    scores = {} if a.no_score else __import__("eval.score", fromlist=["score"]).score(api.eval_true_object(), result["merged_files"])

    clocks = {k: round(v, 1) for k, v in api.clock.items()}
    summary = dict(
        object=os.path.basename(a.object), mode=a.mode, placement=a.placement, seed=a.seed,
        output_points=int(n_pts), raw_object_points=int(result["raw_points"]),
        simulated_time_to_full_scan_min=round(result["sim_time_s"] / 60, 1),
        computer_time_s=round(time.time() - t0, 1),
        robot_stops=result["stations"], size_info=result["size_info"],
        pose_error_mm_eval_only=dict(mean=round(float(errs.mean()), 2), max=round(float(errs.max()), 2),
                                     p90=round(float(np.percentile(errs, 90)), 2)),
        scores_eval_only=scores, collisions=len(api.collisions))
    log_doc = dict(summary=summary, collisions=api.collisions, events=result["events"],
                   agent_clocks_s=clocks, battery_hours_left=api.battery,
                   scanner_battery_used_h={k: round(v, 3) for k, v in api.scanner_on_h.items()},
                   poses_eval_only=pose_rows)
    with open(os.path.join(a.out, "run_log.json"), "w", encoding="utf-8") as f:
        json.dump(log_doc, f, indent=2, default=float)
    log("")
    log("================ RESULT ================")
    for k, v in summary.items():
        log(f"{k:34s}: {v}")
    log(f"wrote {ply} and {os.path.join(a.out, 'run_log.json')}")
    return log_doc


if __name__ == "__main__":
    main()
