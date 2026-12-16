---
title: Hangar Scan
emoji: ✈️
colorFrom: blue
colorTo: gray
sdk: docker
app_port: 7860
pinned: false
---

# Hangar Scan: autonomous multi-sensor scanning (simulation)

Give it an object STL. It finds the object anywhere on the 80 × 72 m hangar floor,
plans and runs scans with real scanners (Leica RTC360) and robots (MiR250), keeps every
scan registered to better than 1 mm, and writes **one stitched PLY in the hangar frame**
plus a run report.

## Quick start

```
python -m venv .venv && .venv\Scripts\activate        (Linux/macOS: source .venv/bin/activate)
pip install -r requirements.txt
python run_pipeline.py --object data/b787_10.stl                       # 787 in place
python run_pipeline.py --object data/standin_part.stl --placement random --seed 3
python -m pytest -q                                                     # includes the separation test
python app.py                                                           # web app at http://localhost:7860
```

Outputs go to `out/`: `scan.ply` (float x,y,z + uchar sensor id, same layout as the sample
submission) and `run_log.json` (summary, collisions, every drive/scan/charge event, agent clocks,
battery, and **eval-only** estimated-vs-true pose errors).

## How it is split (who knows what)

| Folder | Role | Knows the object STL? |
|---|---|---|
| `sim/` | The "real world": hangar + object meshes, scanner physics + noise, robot motion error, collisions, clocks, batteries. Exposes `ScanAPI`. | **Yes** (it is the world) |
| `planner/` | The autonomy: search, view planning, robot routing, registration, merging. Gets only the hangar STL path and `ScanAPI`. | **Never** (enforced by `tests/test_separation.py`) |
| `eval/` | Scoring against the true mesh, run only after the planner finishes. | Yes (judging only) |
| `common/` | Config loading, geometry helpers, surveyed sphere positions. | No |
| `config/system.yaml` | Every hardware number, with datasheet links and marked assumptions. | - |
| `docs/decision_log.md` | Every design choice, the alternatives, and why. | - |
| `app.py`, `Dockerfile` | The shareable link (Gradio, runs in the background, Hugging Face Docker Space ready). | - |
| `tools/` | Helper to build the small stand-in test part. | - |

## Modes
* `practice` (default): about 7 minutes of computer time for a 787 on 8 cores, about 1.6 GB RAM.
* `full`: denser fine scans (better 3 mm coverage), much bigger output and run time.
* `test`: tiny, used by the automated tests.
