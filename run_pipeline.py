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
    ap.add_argument("--mode", default=load_config().get("default_mode", "density"), choices=sorted(load_config()["modes"].keys()))
    ap.add_argument("--placement", default="as_is", help="as_is | random | at:x,y[,yaw[,roll,pitch]]")
    ap.add_argument("--scale", type=float, default=1.0, help="scale the object (simulator only, for test parts)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(ROOT, "out"))
    ap.add_argument("--layout", default=None, help="scanner layout from config (default: active_layout)")
    ap.add_argument("--no-score", action="store_true")
    ap.add_argument("--no-zip", action="store_true", help="skip writing scan.zip")
    ap.add_argument("--keep-raw", action="store_true", help="keep raw tiles (for tools/voxel_sweep.py)")
    a = ap.parse_args(argv)

    cfg = load_config()
    if a.layout:
        cfg["active_layout"] = a.layout
    lay = cfg["layouts"][cfg["active_layout"]]
    cfg["modes"][a.mode].update(lay.get("mode_overrides", {}) if a.mode != "test" else {})
    hangar = a.hangar or repo_path(cfg["hangar_stl"])
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()
    from common import timing
    timing.TOTALS.clear()

    # ---- simulator side (knows the object) ----
    from sim.world import SimWorld
    from sim.api import ScanAPI
    obj_path = a.object
    if a.scale != 1.0:                       # simulator-side test helper: a smaller copy of the part
        import trimesh
        m = trimesh.load(a.object)
        m.apply_scale(a.scale)
        obj_path = os.path.join(a.out, "scaled_object.stl")
        m.export(obj_path)
    world = SimWorld(hangar, obj_path, cfg, placement=a.placement, seed=a.seed)
    gap = world.clearance_to_hangar()
    if gap < 0.3:
        raise ValueError("object placement is %.2f m from hangar structure (needs >= 0.3 m)" % gap)
    api = ScanAPI(world, cfg, seed=a.seed)

    # ---- autonomy side (hangar STL + API only) ----
    from planner.pipeline import Planner
    if a.keep_raw:
        cfg["modes"][a.mode]["keep_raw"] = True
    planner = Planner(hangar, cfg, a.mode, api, os.path.join(a.out, "work"), log=log)
    timing.TOTALS["setup (load meshes, build maps)"] = time.time() - t0
    result = planner.run()
    ply = os.path.join(a.out, "scan.ply")
    with timing.timed("write PLY"):
        n_pts = planner.store.write_ply(result["merged_files"], ply)
    ply_mb = os.path.getsize(ply) / 1e6
    zip_mb = None if a.no_zip else planner.store.zip_file(ply, os.path.join(a.out, "scan.zip")) / 1e6
    t_planner = time.time() - t0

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
    tlo, thi = api.eval_true_object().bounds
    dlo, dhi = np.array(result["extent"][0]), np.array(result["extent"][1])
    found = bool(np.all(dlo <= thi + 0.2) and np.all(dhi >= tlo - 0.2))     # detected box overlaps the true one
    summary = dict(
        object=os.path.basename(a.object), mode=a.mode, layout=cfg["active_layout"],
        rtc360_count=len(lay["fixed"]) + len(lay.get("crane", [])) + len(lay["mobile"]), placement=a.placement, seed=a.seed,
        output_points=int(n_pts), raw_object_points=int(result["raw_points"]),
        ply_mb=round(ply_mb, 1), zip_mb=None if zip_mb is None else round(zip_mb, 1),
        merge=dict(voxel_mm=cfg["modes"][a.mode]["merge_voxel_m"] * 1000,
                   method=cfg["modes"][a.mode].get("merge_method", "first")),
        simulated_time_to_full_scan_min=round(result["sim_time_s"] / 60, 1),
        computer_time_s=round(t_planner, 1),
        runtime_breakdown_s=timing.report(), stored_points=int(result.get("stored_points", 0)),
        speed_options=result.get("speed_options"),
        computer_time_with_scoring_s=round(time.time() - t0, 1), cpu_count=os.cpu_count(),
        robot_stops=result["stations"], size_info=result["size_info"],
        search_found_object_eval_only=found, clearance_to_hangar_m=round(gap, 2),
        detected_extent_m=[[round(float(v), 2) for v in dlo], [round(float(v), 2) for v in dhi]],
        pose_error_mm_eval_only=dict(mean=round(float(errs.mean()), 2), max=round(float(errs.max()), 2),
                                     p90=round(float(np.percentile(errs, 90)), 2)),
        scores_eval_only=scores, collisions=len(api.collisions))
    log_doc = dict(summary=summary, collisions=api.collisions, collision_checks=api.checks, events=result["events"],
                   agent_clocks_s=clocks, battery_hours_left=api.battery,
                   scanner_battery_used_h={k: round(v, 3) for k, v in api.scanner_on_h.items()},
                   poses_eval_only=pose_rows, trace_true_motion=api.trace,
                   crane_bridge_history=[[round(float(v), 2) for v in h] for h in getattr(api, "crane_history", [])],
                   sensors={k: dict(kind=v["kind"], mount=v["mount"],
                                    nominal=[round(float(x), 3) for x in v["nominal"][:3, 3]])
                            for k, v in planner.sensors.items()})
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
