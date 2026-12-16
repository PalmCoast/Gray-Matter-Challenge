# Gray Matter Challenge - practice starter

A small practice version of the GrayMatter Robotics "Hangar Scan Challenge", built so the
steps can be learned one at a time before working on the real brief.

A toy hangar (a plain box) holds a toy "aircraft" made from simple shapes (a cylinder
fuselage, box wings and a tail). A virtual laser scanner scans from stations chosen by the
planner. Each scan is lined up with the known empty hangar (ICP), cleaned, and saved.
At the end the cleaned scans are merged into one point cloud, `out/scan.ply`, and scored.

**This is practice only.** The toy scene is much smaller than the real hangar, and the
practice scanner uses a coarser angular step than a real RTC360 would (see `config/sensors.yaml`).

## How to run

From this folder, using the project virtual environment:

```
C:\Users\colts\gmr-challenge\.venv\Scripts\python.exe run_demo.py
C:\Users\colts\gmr-challenge\.venv\Scripts\python.exe -m pytest -q tests
```

The run takes under a minute. It prints coverage within 3 mm, 10 mm and 100 mm, the
simulated scan time, and writes:

- `out/scans/scan_XX.ply` - each scan after cleaning (hangar and floor removed, thinned to 1 mm)
- `out/scan.ply` - the merged point cloud (the deliverable format)
- `demo/index.html` - a static 3D viewer of the merged cloud; open it in a browser

To view the demo, just double-click `demo/index.html`.

## What each folder does

| Folder / file | What it does | May it know the true object? |
|---|---|---|
| `sim/` | The simulator: builds the toy hangar and toy aircraft, and fires laser rays from a sensor pose with range noise. | Yes - only the simulator |
| `planner/` | The autonomy: finds the object from survey scans, picks a ring of stations, lines each scan up with the known empty hangar using ICP, crops and thins each scan, saves it, and merges from disk. It only receives scan points. | No |
| `eval/score.py` | Scoring, like the judges: share of the true surface with a scan point within 3 mm / 10 mm / 100 mm. | Yes - evaluation only |
| `config/sensors.yaml` | Hardware list (commercial models) and all settings, with assumptions noted. | - |
| `run_demo.py` | The go-between: passes scan requests from the planner to the simulator and hands the points back. | Yes (it owns the simulator) |
| `tests/test_separation.py` | Checks that `planner/` never imports the simulator or scoring, and never names object model files. | - |
| `demo/` | Static Plotly viewer. | - |

## The rules this layout respects

- The planner never reads the object's model and never uses true poses. It knows the
  scanner's *believed* pose (with a small robot positioning error) and the empty hangar.
- Registration and merging are done by our own code (ICP against the empty hangar).

## Steps, in plain English

1. **Survey.** Four quick coarse scans from the corners. Beams that come back shorter than
   they would in the empty hangar hit something new. That shows where the object is.
2. **Plan.** Place 12 stations in a ring around the detected object, and aim each fine scan at it.
3. **Scan and align.** The robot stops a few cm off its target. ICP shifts each scan until the
   walls, floor and roof line up with the known empty hangar.
4. **Clean and save.** Remove hangar and floor points, thin to 1 mm, save `out/scans/scan_XX.ply`.
   Done per scan so memory stays small, and finished scans survive a crash. 1 mm is well
   under the 3 mm scoring tolerance.
5. **Merge and score.** Read the saved scans back, merge, thin to 1 mm, write `out/scan.ply`, score.
