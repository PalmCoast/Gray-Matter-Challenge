# Phase 2 progress notes (box mirror /workspace/gmr-starter, bench outputs /workspace/gmr-bench)

Status 2026-12-16 16:25 ET
- DONE: crane scanner moves (sim/api.move_crane), object-tile beam reader, density tracker + density-driven NBV,
  mean-voxel merge, xyz-only PLY + zip, layouts (full11/lean6/lean5) in config, BOM spec fixes in system.yaml,
  dock charging, collision-check counters + true-motion trace, viewer (viewer/make_viewer.py, three.js),
  MiR250 mesh (DFKI BSD-3) + own RTC360 model, mid-size stand-in (tools/make_midsize_standin.py),
  Gradio app for ZeroGPU Space, Space live (PalmCoastAI/GrayMatter) after fixes: libegl1, STL via LFS,
  open3d add_triangles from plain tensors.
- Live small-part run through the Space (density mode, 40M budget version): 234 s end to end, 3 mm 74.5 %.
- Bench 787 (box, 8 cores):
  - phase-1 practice: 47.4 / 92.4 / 99.6 %, 25.1 min sim, 411 s, 1.1 GB PLY
  - phase-1 full: stopped after 34 min computer, >715M raw points (impractical)
  - tiles (native beams on object only, 24 robot stops, no crane): 77.06 / 98.79 / 99.67 %, 25.6 min sim,
    1491 s computer (+266 s scoring), 453M pts, 5.4 GB PLY (zip 4.2 GB), peak RSS 2.8 GB
- Bug found: density round marked 98 % thin (min over both faces counts the never-visible inner face). Fixing.
- TODO: voxel sweep (running), density 787 full11 + lean5, mid-size, PC sync + commit, Space re-push, report.

Update 17:05 ET
- Voxel sweep on the tiles 787 cloud (mean merge): 1.5 mm 77.04 % / 453M pts / 5.44 GB (zip 4.21);
  2.0 mm 76.99 % / 354M / 4.24 GB (3.32); 2.5 mm 76.89 % / 287M / 3.44 GB (2.71); 3.0 mm 76.59 % / 233M / 2.80 GB (2.22);
  4.0 mm 75.69 % / 150M / 1.80 GB (1.44); 5.0 mm 72.19 % / 104M / 1.25 GB (1.01). 10 mm coverage 98.8 % at every size.
- Config got corrupted by a bad edit (layouts block duplicated) and was repaired; tiles mode now merges at 2.5 mm.
- density 787 run (crane 10 + 17 robot stops + density round) still writing/scoring; the earlier "crash" was a misread.
- Robustness suite added (tools/robustness_suite.py, placements via --placement at:x,y,yaw,roll,pitch, --scale);
  running full11 + lean5 in tiles mode -> /workspace/gmr-bench/suite/suite_results.json
- lean5 787 run failed at start because of the corrupted config; must be relaunched.

Update 17:22 ET
- density 787 full11 (crane 10 stops, 17+16 robot stops incl. density round, 2.5 mm mean): 94.62 / 99.58 / 99.89 %,
  sim 44.0 min, computer 2036 s (contended with sweep), 353M pts, PLY 4.23 GB (zip 3.34), peak 2.7 GB, pose err 0.31 mean, 0 collisions.
- Suite v1 (old logic) full11: corner_SW 1.2 m found 67.1/70.1 %; corner_NW 0.4 m found 18.4/32.7 % (1 stop only);
  under catwalk 0.4 m found 24.2/38.9 % (2 stops, 1 skipped). Fix: candidate rings at 1/1.6/2.5x standoff +
  "every quarter around the object gets a stop if reachable". Suite rerunning (suite_v1 kept).
- Running: suite (full11, lean5, tiles mode) and b_density_lean5 (787, density mode, lean5).

Update 17:57 ET
- Suite v2 found: tile border was one tile (4 cm at 1.5 m) so small-object edges were never read -> border now
  clip(25 % of size, 0.3, 1.0) m; robots may cross unseen corner floor (blind cone under catwalk scanners)
  with +0.2 m clearance. Suite now runs in density mode (full11, lean5): /workspace/gmr-bench/suite.
- So far full11 density: corner_SW 1.2 m 69.4/71.2 % 10.5 min; corner_NW 0.4 m 33.0/49.7 % 7.4 min;
  under catwalk 0.4 m 50.7/57.4 % 7.3 min; all found, 0 collisions.
- pytest 3 passed. default_mode: density added to config.

Update 18:30 ET
- Suite (density mode, before the robot-route fix) complete for full11 and lean5: all 12 cases found, 0 collisions except
  full11 upside_down (1 robot-robot near miss: robots planned only around each other's current spot).
- Fix: a robot now keeps clear of the other robot's whole route while that robot is still driving, and waits if blocked.
  Rerunning upside_down + corner_NW on both layouts -> /workspace/gmr-bench/suite_fix.
- 787 density lean5 (5 RTC360): 96.38 / 99.70 / 99.94 %, sim 43.6 min, computer 2132 s (contended), 401M pts, 4.82 GB PLY,
  pose err 0.31 mean / 0.88 max, 53 stops, 0 collisions, peak 2.3 GB.
  vs full11 (11 RTC360): 94.62 / 99.58 / 99.89 %, sim 44.0 min, 2036 s, 353M pts, 4.23 GB.
- BOM estimate: RTC360 package about $82.9k new / $39.6k used. full11 new $1.126M; lean5 new about $0.62M, lean5 used about $0.41M.

Update 18:45 ET
- tools/searchability.py (hangar STL + config only): share of the floor where a 0.3 m cube gets >= 20 survey beams
  from >= 1 / >= 2 static scanners: full11 99.6/98.8 %, lean7m (4 mid-wall 6 m units + crane) 98.8/94.9 %,
  lean6 95.9/61.0 %, lean7 (4 corners) 95.6/73.1 %, lean5 89.8/39.8 %.
- Running: suite lean7m (density) and 787 density lean7m; suite_fix (upside_down, corner_NW on full11/lean5).

Update 18:40 ET
- New general fixes: (1) robot candidate stops are kept only if a robot can actually drive there (connected safe floor);
  (2) if a chosen stop is unreachable, use the nearest reachable floor within 1.5 m. corner_SW lean7m 56.9 -> 68.7 % (3 mm).
- suite_final (full11 5/6, lean7m 6/6, lean5 6/6 done): all found, 0 collisions, 0 skipped stops. Regression: under_catwalk
  dropped to ~25 % (3 stops) because the reachability check used +0.2 m clearance on seen floor too. Fixed to match path
  planning (seen floor normal clearance, unseen +0.2); retesting -> suite_fix3.
- 787 lean7m run: merging (started 17:47, code before these fixes).

Update 18:50 ET
- 787 density lean7m (7 RTC360): 96.07 / 99.71 / 99.96 %, sim 42.9 min, computer 2874 s (shared CPU with 4 other jobs),
  386M pts, PLY 4.63 GB, 50 stops, pose err 0.30 mean / 0.72 max, 0 collisions.
- suite_final full11 done (6/6). Path fallback now also uses "seen floor normal clearance OR unseen +0.2" (same as the
  reachability check). Retesting corner_SW + under_catwalk on lean7m -> suite_fix4.

Update 19:05 ET
- Root cause of corner skips: a robot parked legally inside the planning margin (near a wall/object) could not leave,
  and the reachability check then saw no reachable floor at all. Fix: open the 0.8 m disc around where a robot stands
  for planning. lean7m: corner_SW 65.3 % (2 skipped), under_catwalk 50.9 %, corner_NW 34.6 %.
- Final suite on final code running: /workspace/gmr-bench/suite_final2_{full11,lean7m,lean5}.

Update 19:10 ET
- suite_final2 (final code) done for full11 / lean7m / lean5: all 18 found, 0 collisions. Table in decision_log section 19.
- Recommendation: lean7m (4 mid-wall 6 m catwalk units + crane + 2 MiR250 = 7 RTC360): about $0.79M new / $0.49M used,
  vs full11 $1.13M / $0.65M, lean5 about $0.63M / $0.41M. active_layout set to lean7m.
- PLY: 2.5 mm mean merge, float32 xyz, zipped (4 mm option documented for ~1.8 GB).
- Next: sync + commit on PC, re-push Space.
Update 19:13 ET - PC commit 955c111 (no push); PC test-mode run OK (numpy 2.5.5, open3d 0.20). Re-pushing Space.
Update 19:18 ET - Space re-pushed (commit 98b5256708), RUNNING; live small-part density/lean7m run OK (see live_part2.log).

Update 19:32 ET - Daniel approved lean7m as THE submission layout. Next: (1) certified-used RTC360 research + BOM, (2) max20 comparison layout, (3) runtime/crane/viewer, (4) sync+commit, Space.
Update 19:34 ET - Step 1 done: Leica CPEC sells certified pre-owned RTC360 (EUR 29,695 + tax, 1-yr warranty, Blue cert). lean7m BOM: new 788,441 / certified used 430,381. Files: graymatter/bom/bom_draft.csv + bom_notes.md (full11 kept as *_full11_base).
Update 19:36 ET - Step 2: max20 = 8 catwalk + 3 low corner wall units (2.0 m; NE corner is the stair tower) + crane + 4 MiR250 with RTC360 = 16 RTC360 + 4 MiR250 = 20 devices. tools/max20_design.py showed low wall units only help locally (each ~3 % of the 1-3 m wall band), so they go to corners, the worst-served floor. Searchability max20 99.7/99.3 %.
Update 19:37 ET - launched suite_max20 and 787 b_density_max20.
Update 19:40 ET - Viewer opened in headless Chrome (Playwright, SwiftShader WebGL): renders hangar, spheres, robot/crane paths, FOV domes, panel; no page errors. Fixed: fixed-scanner domes were too dense (now faint, with a 'fields of view' toggle); paths coloured for 4 robots. Screenshots /workspace/gmr-bench/viewer_shot*.png. max20 BOM: graymatter/bom/bom_max20_comparison.csv new 1,695,435 / cert used 877,011.
Update 19:40 ET - bom_notes.md: max20 section added.
Update 20:02 ET - suite_max20 done (all found, 0 collisions): corner_SW 71.6/74.0, corner_NW 53.9/69.4, under_catwalk 50.6/56.8, upside_down 74.6/77.6, tilted 97.7/99.1, midsize 97.7/99.3. decision_log section 21 written (787 max20 pending).
Update 20:06 ET - PC commit f10aa73 (no push).
Update 20:10 ET - Daniel's crane4 request: 10 devices = 4 RTC360 on the crane (hook/trolley CRANE + 3 under the bridge girder at y -22/0/+22, 2 m outriggers, all move with the crane, one clock) + 4 catwalk 6 m mid-walls + 1 MiR250 with RTC360. Also crane4_norobot (4 crane + 6 catwalk). Sim: move_crane now moves every crane scanner together.
Update 20:13 ET - searchability crane4 99.1/97.3 %, crane4_norobot 99.7/98.5 %. Test-mode small part: crane4 71.2 % 3 mm, norobot 35.8 % (no close-up views). Launched suite_crane4 + 787 b_density_crane4 (max20 787 still running).
Update 20:13 ET - BOM crane4: new 891,040 / cert used 430,677 (norobot 904,005 / 392,490).
Update 20:21 ET - 787 max20: 96.87 / 99.74 / 99.97 %, sim 43.3 min (crane is the bottleneck, so 4 robots do not shorten it), computer 2259 s, 410M pts, 4.9 GB, 55 robot stops, 0 collisions, pose 0.28/0.49 mm. Launched suite crane4_norobot.
Update 20:40 ET - suite crane4 done: all found, 0 collisions; coverage = lean7m within ~1 pt, sim time 1.5-2x longer (one robot). crane4_norobot 5/6: much worse on small parts (e.g. under_catwalk 4.2 % at 3 mm).
Update 20:47 ET - Daniel locked lean7m as final; crane4 rejected. crane4 787 run killed in the density round at sim t=2237 s (not completed). crane4_norobot midsize 53.5/69.9.
Update 20:48 ET - decision_log section 22: final comparison table, lean7m locked.
Update 20:54 ET - PC commit b686c56 (no push). Space re-pushed (6ecb775a84), lean7m default.

Update 20:55 ET - Next phase: runtime toward 20 min (lean7m density), crane girder moves, final 787, commit/Space.
Update 20:55 ET - Step 1: profiling an uncontended 787 lean7m density run under cProfile -> /workspace/gmr-bench/prof_before.out
- 21:32 Baseline profile (cProfile, uncontended, pre-change code) of 787 lean7m density finished: computer 1873 s (31.2 min) excl. scoring, 3mm 96.04 / 10mm 99.73 / 100mm 99.96, 386.2M raw pts, 0 collisions. Biggest costs (tottime): store.add tile binning np.unique(axis=0) ~617 s, near_sphere k-d tree 246 s, final merge 243 s, ray casting 181 s, ICP 110 s, density.add 100 s, pose apply/beam directions 100 s, PLY write 10 s. Started midsize baseline for per-change A/B.
- 21:43 Midsize A/B harness (lean7m density, midsize stand-in off centre): baseline code 248.9 s computer, 3mm 98.36. New code with all speed options off (only farther_than 25 cm grid + near_sphere prefilter + moving girder): 226.8 s, 3mm 98.10, BUT one AMR stop had a 0.5 m pose error (ICP slid, then sphere search found 0 spheres) -> 1.2M ghost points. Fixed in registration: if the ICP pose finds <4 spheres, retry the sphere search from the odometry guess. Re-running the A/B chain (v0b..v4) sequentially, uncontended.
- 22:10 A/B results (midsize, uncontended, each vs the previous): (1) per-scan voxel average: 227.8 -> 172.3 s (store.add 42.7 -> 1.4 s, merge 16.2 -> 6.3 s), 3mm 98.11 -> 98.07 = KEEP. Registration retry fix re-run (prereduce, serial): 183.9 s, 3mm 98.66, pose max 0.45 mm. (2) 3 worker threads for per-scan filtering while beams are read: 183.9 -> 168.1 s, identical cloud = KEEP. (3) crop to object box: 168.1 -> 179.3 s (slower: the hangar test is already cheap), 3mm 98.64 -> 98.65 = DROP (off by default). (5) float32 noise + no trig: sim noise 23.1 -> 19.0 s, total 183.9 -> 178.2 s, 3mm 98.66 -> 98.30 (-0.36) = within rule but tiny gain; left OFF to keep the exact float64 noise model. Started 787 lean7m density run with final settings (uncontended).
- 22:31 Final 787 lean7m density (final code, uncontended): 96.03/99.73/99.96, RMS 1.51 mm, 42.9 sim min, computer 854.6 s (was 1873 s), 386.2M pts, 4.63 GB, 0 collisions, pose 0.29/0.72 mm. pytest 5 passed (new tests/test_crane_girder.py). Viewer girder moves (headless check). decision_log section 23 added.
