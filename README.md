---
title: GrayMatter
emoji: 🏆
colorFrom: gray
colorTo: red
sdk: gradio
sdk_version: 6.33.1
python_version: '3.12'
app_file: app.py
pinned: false
license: mit
short_description: Hangar scan challenge
---

# Hangar Scan: autonomous multi-sensor scanning (simulation)

Give it an object STL. It finds the object anywhere on the 80 x 72 m hangar floor,
plans and runs scans with real hardware models (Leica RTC360 scanners on the catwalks,
on the overhead crane and on two MiR250 robots), keeps every scan registered to well
under 1 mm with surveyed reference spheres, and writes **one stitched PLY in the hangar
frame**, a **3D replay viewer** and a **run report**.

## Quick start (local)

```
python -m venv .venv && .venv\Scripts\activate        (Linux/macOS: source .venv/bin/activate)
pip install -r requirements-dev.txt
python run_pipeline.py --object data/standin_part.stl --placement random --seed 3
python run_pipeline.py --object path/to/b787_10.stl --mode density             # 787
python run_pipeline.py --object data/midsize_standin.stl --placement random --seed 5
python run_pipeline.py --object data/standin_part.stl --layout full11          # default is lean7m (7 RTC360); full11 = 11, lean5 = 5
python viewer/make_viewer.py out                                               # out/viewer.html
python -m pytest -q                                                            # includes the separation test
python app.py                                                                  # web app at http://localhost:7860
```

Outputs in `out/`: `scan.ply` (binary little-endian, float32 x y z), `scan.zip` (the same,
zipped for download), `run_log.json` (summary, collisions and collision-check counts, every
drive / crane move / scan / charge with true positions, agent clocks, batteries, and
**eval-only** estimated-vs-true pose errors) and, after `make_viewer.py`, `viewer.html`.

## Hugging Face Space
This repo is a Gradio Space (front matter above). `app.py` is at the root, `requirements.txt`
pins Python wheels, `packages.txt` adds the two system libraries open3d needs. Runs are CPU-only
in a background thread with live progress. The `Dockerfile` is only an optional local alternative.

## How it is split (who knows what)

| Folder | Role | Knows the object STL? |
|---|---|---|
| `sim/` | The "real world": hangar + object meshes, scanner physics + noise, robot and crane motion error, collisions, clocks, batteries. Exposes `ScanAPI`. | **Yes** (it is the world) |
| `planner/` | The autonomy: search, density-driven view planning, robot routing, registration, merging. Gets only the hangar STL path and `ScanAPI`. | **Never** (enforced by `tests/test_separation.py`) |
| `eval/` | Scoring against the true mesh, run only after the planner finishes. | Yes (judging only) |
| `common/` | Config loading, geometry helpers, surveyed sphere positions. | No |
| `viewer/` | Builds the static three.js replay from run_log.json + the output cloud. | No |
| `config/system.yaml` | Every hardware number with datasheet links, scanner layouts, run modes. | - |
| `docs/decision_log.md` | Every design choice, the alternatives, the benchmarks, and judge Q&A. | - |
| `assets/models/` | MiR250 mesh (DFKI-NI mir_robot, BSD-3-Clause) and our RTC360 model. | - |
| `tools/` | Stand-in test objects, viewer models, the voxel-size sweep. | - |
