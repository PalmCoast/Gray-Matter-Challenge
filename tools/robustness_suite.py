"""Robustness suite: small and mid-size objects in awkward places.

Judges may drop objects in corners, along walls or under the catwalk. For each
case and each scanner layout we run the whole pipeline and record: did the
search find the object, coverage within 3 / 10 mm, simulated time, collisions.
The planner never sees these placements; only the simulator does.

    python tools/robustness_suite.py --layouts full11 lean5 --mode tiles
"""
import argparse
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import run_pipeline        # noqa: E402

PART = os.path.join(ROOT, "data", "standin_part.stl")        # about 1.2 x 0.66 x 0.58 m
MID = os.path.join(ROOT, "data", "midsize_standin.stl")      # about 8.2 x 7.2 x 3.9 m

# name, object, scale, placement "at:x,y,yaw,roll,pitch", what it tests
CASES = [
    ("corner_SW_1.2m", PART, 1.0, "at:-38.0,-34.2,30", "1.2 m part in the south-west corner (next to robot A's dock), ~1.4 m from both walls"),
    ("corner_NW_0.4m", PART, 0.35, "at:-38.3,34.3,75", "0.4 m part in the north-west corner, ~1.5 m from both walls"),
    ("under_catwalk_stairs_0.4m", PART, 0.35, "at:33.0,34.6,10", "0.4 m part under the 6 m catwalk deck, next to the stair tower"),
    ("upside_down_1.2m", PART, 1.0, "at:12.0,-15.0,140,180,0", "1.2 m part upside down"),
    ("tilted_0.6m", PART, 0.5, "at:-6.0,9.0,20,35,15", "0.6 m part tilted 35 / 15 degrees"),
    ("midsize_off_centre", MID, 1.0, "at:-21.0,17.0,37", "8 m stand-in off centre, rotated 37 degrees"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layouts", nargs="+", default=["full11", "lean5"])
    ap.add_argument("--mode", default="tiles")
    ap.add_argument("--out", default=os.path.join(ROOT, "out", "suite"))
    ap.add_argument("--only", nargs="*", default=None)
    a = ap.parse_args()
    rows = []
    path = os.path.join(a.out, "suite_results.json")
    if os.path.exists(path):
        rows = json.load(open(path))
    done = {(r["case"], r["layout"]) for r in rows}
    for layout in a.layouts:
        for name, obj, scale, place, note in CASES:
            if (a.only and name not in a.only) or (name, layout) in done:
                continue
            out = os.path.join(a.out, layout, name)
            t = time.time()
            row = dict(case=name, layout=layout, note=note)
            try:
                doc = run_pipeline.main(["--object", obj, "--scale", str(scale), "--placement", place,
                                         "--mode", a.mode, "--layout", layout, "--out", out, "--no-zip"],
                                        log=lambda *x: None)
                s = doc["summary"]
                sc = s["scores_eval_only"]
                row.update(found=s["search_found_object_eval_only"], cov3=sc["coverage_3mm_pct"],
                           cov10=sc["coverage_10mm_pct"], sim_min=s["simulated_time_to_full_scan_min"],
                           collisions=s["collisions"], stops=s["robot_stops"],
                           skipped=sum(1 for e in doc["events"] if "skipped_stop" in e),
                           clearance_m=s["clearance_to_hangar_m"], computer_s=s["computer_time_s"])
                try:
                    os.remove(os.path.join(out, "scan.ply"))
                except OSError:
                    pass
            except Exception as e:
                row.update(found=None, error=repr(e)[:300])
            row["wall_s"] = round(time.time() - t, 1)
            rows.append(row)
            print(json.dumps(row), flush=True)
            os.makedirs(a.out, exist_ok=True)
            json.dump(rows, open(path, "w"), indent=2)


if __name__ == "__main__":
    main()
