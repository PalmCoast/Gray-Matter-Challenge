# Decision log

Each entry: what we chose, what else we considered, and why. Numbers come from
`config/system.yaml` (datasheet links live there). "ASSUMPTION" marks a value we could
not confirm from a public datasheet yet.

## 1. The main lesson from GMR's sample run
GMR's sample submission scored **0.13 % within 3 mm**. Two causes: (a) registration RMS
about 20 mm, because the robot pose came from odometry (15 mm xy, 0.2° yaw noise) and ICP
against the smooth hangar barely helped; (b) the output was voxelized at 3 cm, which by
itself makes 3 mm impossible. Their run also took 5.2 simulated hours.

So the whole design follows three rules:
1. **Pose accuracy well under 3 mm** for every scan, measured and logged (eval-only) in mm.
2. **Never thin coarser than 1–2 mm**; keep points dense (practice merges at 1.5 mm, full at 1 mm).
3. **Work in parallel** and model the real time it takes to reach coverage.

Result: estimated-vs-true pose error is about **0.3 mm mean, under 0.7 mm max** on the 787
run, and 3 mm coverage is limited by how many beams we read, not by registration.

## 2. Hardware choice
**Chosen:** 11 Leica RTC360 terrestrial scanners plus 2 MiR250 robots (13 of the 20 allowed sensors).
* 4 RTC360 fixed on the 12 m catwalk corners, 4 on the 6 m catwalk mid-sides, 1 hung
  upside-down from the parked crane hook at 19 m over the hangar (looks down on wings and fuselage top).
* 2 RTC360 on MiR250 robots at 0.6 m height, for the belly, gear, engine undersides and the far sides.

**Why the RTC360:** about 1.9 mm @ 10 m 3D accuracy, 2M points/s, 130 m range, HDR
imaging, a full dome in under 2 minutes. That is the best accuracy-per-second of the
survey-grade TLS options, and it is a common, documented product (price and datasheet are easy to show in the BOM).

**Alternatives considered:**
* Structured-light / laser-line sensors (Gocator, Zivid, Artec): sub-0.1 mm, but a field of
  view of tens of cm. A 2,100 m² aircraft would need tens of thousands of views and a
  precise arm. Rejected for whole-object scanning; a good phase-2 add-on for detail areas.
* Cheaper scanners (Faro Focus, Leica BLK360): BLK360 is slower and noisier (about 4 mm @ 10 m);
  Focus is comparable but we standardized on one scanner type for one noise model.
* Lidar spinners (Ouster, Velodyne): cm-level noise. Rejected because of the 3 mm target.
* Drones: battery and safety constraints indoors, and a hard pose problem. Rejected.

## 3. Using the hangar structure (catwalks and crane)
The hangar has catwalks around the inner perimeter (deck tops at 6 m and 12 m, 1.5 m
wide, 1.1 m guardrails) and a double-girder crane (runway undersides at 20 m, bridge
parked at x = -12, trolley at y = 6, hook down to 19.5 m).
* **Fixed scanners on the catwalks**: placed on the deck behind the guardrail with the head
  just above the rail (13.45 m and 7.45 m). They never move, so they are surveyed once and
  their pose is essentially exact. They see the top surfaces of a big object and the whole floor
  for the search step.
* **Crane scanner (inverted)**: phase 1 kept it parked at the hook. Phase 2 moves it: it hangs
  on a rigid bracket under the trolley, the bridge runs along x and the trolley along y, so it can
  stop over any part of the object at 19 m (13 m above a 787 wing). It is the only sensor that sees
  wing and fuselage tops from close enough for 3 mm. See section 13.
* **Alternatives**: a carriage riding the catwalk rail (more viewpoints from the same mount,
  same pose quality if registered to spheres), and moving the crane bridge/trolley. Both are
  good upgrades. Phase 2 does move the crane scanner. Simulation simplification: in the supplied
  hangar STL the crane is merged into the same mesh piece as the inner walls, so the crane *mesh*
  stays drawn at its parked spot while the scanner moves. The bridge is above the scanner, so it
  cannot block the scanner's downward view; it only means the parked bridge still shadows a strip
  of roof for the catwalk scanners, which does not affect the object.

## 4. How poses are known (Rule 8)
* Every capture starts from the **commanded pose** plus realistic error: fixed units 5 mm and
  0.05° install error; robots get MiR250 arrival error (σ 30 mm xy, 2° yaw) plus a small floor tilt.
* Step 1, **coarse ICP** against a point sample of the hangar STL (multi-scale, point-to-plane).
  This gets to a few mm (survey scans stop here; they are only used for search).
* Step 2, **sphere resection**: 200 mm reference spheres are surveyed into the hangar frame
  (σ 0.5 mm) on the walls at 1.5 m and 3 m and along the catwalk rails. The planner predicts
  which spheres are visible, reads a fine beam window on each one, fits each centre with a
  known-radius least-squares fit, rejects bad fits, and solves the pose with a robust Kabsch
  fit on 4+ spheres. This is how real survey crews register TLS scans.
* The estimated pose (not the truth) is used to put points into the hangar frame. Estimated vs
  true pose error is logged in run_log.json under `poses_eval_only` and never used by the planner.

## 5. Search and viewpoint planning (scale-aware)
1. **Search**: every fixed scanner does one quick low-resolution dome (26 s). Points more than
   10 cm from the known hangar (and not on a sphere) are object candidates. This covers the full
   80 × 72 m floor without driving.
2. **Object sketch**: candidates are thinned to 15 cm with outlier removal; the extent tells us
   the object size (a 1 m part and a 68 m aircraft use the same code).
3. **Fine fixed scans**: each fixed scanner reads only the angle window that contains the object,
   at the finest step that fits the beam budget for the mode.
4. **Robot stops**: candidate stops are laid around (and under) the extent with spacing
   clip(0.15 × size, 0.8 m, 6 m) and standoff clip(0.3 × size, 1.5 m, 6 m). A greedy next-best-view
   picks stops that add the most new, well-angled, close surface (weight min(1, (6/d)²)), with
   low/upward-looking views counted for undersides the high scanners cannot see.
5. **Routing**: an occupancy grid (0.25 m) built only from floor the scanners have actually seen,
   inflated by the robot size + 1 m clearance; A* with line-of-sight shortcuts. Stops are split between
   the two robots; outside stops first, then stops under the object.

## 6. Collisions
The simulator checks every drive: the robot footprint against the hangar and against the object
(sim side only, 2 cm), and robot vs robot (0.98 m centre distance). Fixed catwalk scanners are
checked against the object at startup. The crane girder moves with the hook (`common/crane_geom.py`)
and is collision-checked against the object on every bridge move (434 checks, 0 collisions on the
final 787 run, section 23). Collisions are logged to
`run_log.json`. The planner avoids them by planning only through seen-free floor, blocking a
1.6 m disc around the other robot, and skipping/deferring stops it cannot reach safely.
An early run found AMR_B's dock inside the stair tower footprint (2 hangar collisions); the dock was
moved and hangar structure below 2.5 m is now treated as a floor obstacle. Current runs: 0 collisions.

## 7. Time model
Simulated time = drive (trapezoid: 1.2 m/s cruise, 0.3 m/s²) + turns (60°/s, ASSUMPTION)
+ 3 s settle + scan time (RTC360 high 102 s / medium 51 s / low 26 s, now confirmed by the RTC360 user
manual and the BIM Learning Center) + crane moves (bridge 0.5 m/s, trolley 0.33 m/s, 15 s settle,
ASSUMPTION) + charging. HDR colour imaging is off (it would add about 60 s per scan and we do not use
colour). Fixed scanners, the crane and both robots work at the same time; total time is the latest
agent clock. MiR250 acceleration is 0.3 m/s2 (MiR250 spec v2.81, at maximum payload).
Batteries: MiR250 13 h run, charge 1:16 of run time. RTC360: 2 x GEB461 (current Leica equipment
list; older papers say GEB361/GEB364), 4 h run, about 4 h to charge two on the GKL341.
**Charging (phase 2):** a robot whose next leg would leave it under 25 % battery now drives back to
its own dock, charges there, and carries on. The simulator refuses to charge a robot that is not on
its dock. In our runs (under an hour) the 13 h battery never gets that low, so it has not triggered yet.

## 8. Output density and size
Every scan is cleaned as it arrives (hangar and spheres removed, range-capped: 45 m fixed, 20 m mobile),
written to 4 m tiles on disk, and merged per tile at 1.5 mm (first point per voxel). Memory stays
around 1.6 GB even for the 787. The trade-off is file size: the 787 practice PLY is about 84 M points
(1.1 GB). Full mode is denser and bigger.

## 9. Practice vs full mode
Practice reads at most 6 M object beams per capture (enough for about 92 % within 10 mm on the 787 in ~7
minutes of computer time). Full mode reads up to 60 M beams, a finer registration step, and 60 robot stops,
for better 3 mm coverage at the cost of computer time and output size.

## 10. Values checked against the BOM research (phase 2)
* Fixed from /workspace/graymatter/bom: MiR250 acceleration 0.5 -> **0.3 m/s2**; RTC360 charge
  3 h -> **4 h** (GKL341, 1-2 batteries); battery name -> **GEB461**; HDR imaging **off**.
* The 3 mm (high) setting only reaches **65 m**. The simulator now enforces that, and our keep
  ranges (45 m fixed, 20 m mobile) stay inside it.
* Still assumptions: MiR250 turn rate (60 deg/s), crane speeds and settle time.

## 11. Real product models in the viewer (Rule 16)
* **MiR250**: the real base mesh from the DFKI-NI `mir_robot` ROS package
  (`mir_description/meshes/visual/mir_250_base.stl`, 0.80 x 0.58 x 0.27 m, matches the datasheet).
  Licence **BSD-3-Clause**, (c) Martin Guenther (DFKI GmbH) and contributors. Licence text in
  `assets/models/LICENSE-mir_robot.txt`. We cut it down to 6,000 triangles so the viewer stays light.
* **Leica RTC360**: we found no freely licensed mesh we may download. The Sketchfab model needs an
  account (we do not sign in to sites) and its licence could not be checked; TurboSquid / 3dmodels.org
  are paid. So `assets/models/rtc360_from_datasheet.stl` is **our own model built from the datasheet**
  (120 x 240 x 230 mm, two side housings, the rotating mirror drum between them, carry handle, round
  base). Not a box, and free of licence issues. If GMR wants the exact shape, a licensed mesh can be
  dropped into the same file name.
* Reference spheres, tripods and brackets are simple shapes we draw ourselves.

# Phase 2

## 12. Why 3 mm coverage was stuck at 47 %, and what fixed most of it
We measured where the phase 1 787 cloud failed. Up-facing surfaces (wing and body tops,
35 % of the area) were only 13 % covered within 3 mm; undersides 75 %, sides 55 %. At the failed
spots the nearest point was about 5 mm away *sideways* but only about 1 mm off the surface. So the
problem was **spacing between points, not noise or registration**.

**Fix 1: read only the beams that hit the object ("object tiles").** A real RTC360 records the whole
dome at the chosen setting anyway; what costs us is *processing* beams. We split the dome into
1.5 x 1.5 degree tiles and only process tiles that contain the object sketch (plus a border). From a
robot next to a 787 that skips the floor, roof and walls, so we can afford the scanner's full native
3 mm @ 10 m density on the object. Result on the 787: **47 % -> 77 % within 3 mm, 92 % -> 98.8 % within
10 mm**, same 24 robot stops, same simulated time (about 25 minutes).

**Fix 2 (tried): move the crane scanner over the object and add density-driven extra scans.** The
planner now counts its own points per 15 cm patch and per viewing direction, finds patches that are
still thin, and picks extra crane / robot stops that add the most density there (next-best-view on
thin areas), reading only the beams that point at thin patches. See the benchmark table for what it
bought and what it cost.

**Phase 1 "full" mode** (one big rectangle of beams at a 60 M budget, 60 robot stops) was stopped after
34 minutes of computer time with over 700 M raw points still growing: not practical on an 8-core host.

## 13. 787 benchmark: options compared (box, 8 vCPU)
Computer times for the earlier phase 2 runs were measured while other runs shared the CPU, so they are upper
bounds. The lean7m row is the final uncontended run (section 23). Same object (b787_10.stl in place), same noise, same registration.

| option | RTC360s | 3 mm | 10 mm | 100 mm | simulated time | computer time | output points | PLY |
|---|---|---|---|---|---|---|---|---|
| phase 1 practice (window, 6 M beams/scan, 1.5 mm first-point) | 11 | 47.4 % | 92.4 % | 99.6 % | 25.1 min | 7 min | 84 M | 1.1 GB |
| phase 1 full (60 M beams/scan, 60 stops) | 11 | stopped | | | | > 34 min, > 700 M raw points | | |
| **tiles**: only beams on the object, native density, 24 robot stops, no crane moves | 11 | 77.1 % | 98.8 % | 99.7 % | 25.6 min | 25 min | 453 M (1.5 mm) | 5.4 GB (3.4 GB at 2.5 mm) |
| **density**: tiles + crane over the object (10 stops) + one density round (6 crane + 16 robot stops on thin patches), 2.5 mm mean merge | 11 | **94.6 %** | 99.6 % | 99.9 % | 44.0 min | 34 min | 353 M | 4.2 GB (zip 3.3) |
| density, lean5 layout (2 catwalk corners + crane + 2 robots, more robot stops) | 5 | **96.4 %** | 99.7 % | 99.9 % | 43.6 min | 36 min | 401 M | 4.8 GB |
| density, lean7m layout (4 mid-wall catwalk units + crane + 2 robots). Final run: RMS 1.51 mm, pose error 0.29 / 0.72 mm, 434 girder checks, 0 collisions | 7 | **96.03 %** | 99.73 % | 99.96 % | 42.9 min (42:52) | 854.6 s | 386.2 M | 4.63 GB |

What each step bought: reading only object beams took 3 mm coverage from 47 % to 77 % at no extra
hardware time. The moving crane plus density-driven extra scans took it to about 95 %: the tops of the
wings and body were the thin part, and only the crane sees them up close. The price is about 19 more
minutes of simulated time (the crane is slow) and more computer time. On the 787 the catwalk scanners
add little coverage: the lean layouts reach the same or slightly better 3 mm coverage because their
robots get more stops. **So the catwalk scanners are not there for 787 coverage; they are there for
search (section 18).**

Practical on a hosted 8-vCPU machine: a 787 density run is about 30-35 minutes of computer time and a
3-5 GB PLY. Under 20 minutes would mean dropping the density round (tiles mode: 77 %, 25 min) or reading
fewer beams per scan; we chose coverage.


## 14. PLY size: the merge voxel
3 mm coverage needs points no more than about 4 mm apart everywhere. On a 2,128 m2 aircraft that is
at least about 90-130 million points even if they were perfectly spread, so **a 787 cloud with high 3 mm
coverage is unavoidably more than about 1 GB** as float32 x y z. What we can control is waste: overlapping
scans pile up points in some places. We merge per voxel and keep the **average** point of each voxel
(averaging overlapping scans also cancels some noise). Sweep on the same 787 scan:

| merge voxel | 3 mm | 10 mm | points | PLY | zip |
|---|---|---|---|---|---|
| 1.5 mm | 77.04 % | 98.78 % | 453 M | 5.44 GB | 4.21 GB |
| 2.0 mm | 76.99 % | 98.78 % | 354 M | 4.24 GB | 3.32 GB |
| **2.5 mm (chosen)** | **76.89 %** | 98.79 % | 287 M | 3.44 GB | 2.71 GB |
| 3.0 mm | 76.59 % | 98.78 % | 233 M | 2.80 GB | 2.22 GB |
| 4.0 mm | 75.69 % | 98.80 % | 150 M | 1.80 GB | 1.44 GB |
| 5.0 mm | 72.19 % | 98.79 % | 104 M | 1.25 GB | 1.01 GB |

**Decision:** 2.5 mm keeps 3 mm coverage within 0.15 points of 1.5 mm and cuts the file by 37 %.
If a smaller download matters more than the last point of coverage, 4 mm gives a third of the size for
-1.4 points (set `merge_voxel_m: 0.004`). The PLY is now float32 x y z only (12 bytes a point, the
sensor id column is gone) and the app returns it zipped. Zip only saves about 20 % on float data.

## 15. Robots charge at their dock
A robot whose next leg would leave it below 25 % battery drives back to its own dock, charges at the
MiR250's 1:16 ratio, then continues. The simulator refuses to charge a robot that is not on its dock.
With a 13 h battery and runs under an hour it has not triggered in our runs; it is there for long jobs.

## 16. Replay viewer (Rule 16/17)
`viewer/make_viewer.py` turns a run into one static `viewer.html` (three.js from a CDN, 20 frames/s,
play / pause / speed / time slider). It shows the hangar, the surveyed spheres, the catwalk scanners, the
crane scanner moving, both MiR250 robots driving their real (true, not planned) paths, each scanner's field
of view (a dome with the 60 degree blind cone cut out, radius = the range we keep) while it scans, the
collision-check counts per pair (robot vs hangar / object / robot, crane vs object / hangar) and any
collision events as red markers at the moment they happen, plus a thinned copy of the stitched cloud.
It reads run_log.json and the output cloud only, never the object STL. The Gradio app returns it.

## 17. Hosting
The Space (PalmCoastAI/GrayMatter) is a Gradio-SDK Space on ZeroGPU hardware. We never use the GPU:
everything runs on CPU in a background thread with live progress. ZeroGPU only needs one
`@spaces.GPU` function to exist, so there is a tiny one the app never calls. Fixes needed to get it
running: `libegl1` in packages.txt, STL files stored through Git LFS, and building open3d ray-casting
scenes from plain arrays instead of `TriangleMesh.from_legacy`.

## 18. Scanner layout and cost: reliability of search first
Cost matters (GMR judges cost-effectiveness), and one new RTC360 package is about $83k, so every
scanner must earn its place. Our framing: **the fixed catwalk scanners make the whole 80 x 72 m floor
reliably searchable**, so an object of any size, dropped anywhere (corner, along a wall, under a catwalk,
next to the stair tower), is found in the first 26-second survey without driving. The robots and the crane
then do the close-up work. The robots cannot search well themselves: they only drive over floor a laser
has already seen, so a layout that cannot see the floor cannot safely send robots to it either.

We measured search reliability directly (tools/searchability.py, hangar STL only): for every 0.5 m floor
cell, does a 0.3 m object get at least 20 survey beams from at least one, and from at least two, static
scanners (line of sight through catwalks, stair tower and crane, blind cones, range)?

| layout | RTC360s | floor searchable (>= 1 scanner) | (>= 2 scanners) | BOM, new RTC360s | BOM, used RTC360s |
|---|---|---|---|---|---|
| full11: 8 catwalk + crane + 2 robots | 11 | 99.6 % | 98.8 % | $1.13 M | $0.65 M |
| **lean7m: 4 mid-wall (6 m) catwalk + crane + 2 robots** | 7 | **98.8 %** | **94.9 %** | about $0.79 M | about $0.43 M |
| lean7: 4 corner (12 m) catwalk + crane + 2 robots | 7 | 95.6 % | 73.1 % | about $0.79 M | about $0.49 M |
| lean6: 3 catwalk + crane + 2 robots | 6 | 95.9 % | 61.0 % | about $0.71 M | about $0.45 M |
| lean5: 2 catwalk corners + crane + 2 robots | 5 | 89.8 % | 39.8 % | about $0.63 M | about $0.41 M |

(BOM: base design total from /workspace/graymatter/bom minus about $82.9k per RTC360 removed new, or
$39.6k used; small items such as spare batteries scale a little too.) The corner units at 12 m look
down on the corners from inside their own 60-degree blind cone, which is why the 6 m mid-wall units
search better per scanner.

Robustness suite: section 19. All layouts found every object with 0 collisions; lean5 lost 9-19 points of
3 mm coverage on small parts in a corner and under the catwalk; lean7m matched full11 except one corner (-4).

**Recommendation: lean7m** (7 RTC360: 4 on the 6 m catwalk mid-walls, 1 on the crane, 2 on MiR250s).
It keeps search reliability within about 1 point of the 11-scanner design (almost all of the floor seen by
two scanners), matched it on the suite except one corner part (-4 points), beat it on the 787, and cuts the BOM by about $330k. lean5 is
cheaper still and scored well on every object we tried, but about 10 % of the floor is not reliably
searchable with it, and only 40 % is seen twice: a small part dropped in one of those spots could be missed
entirely, which scores zero. Buying used RTC360s (about $40k each) brings lean7m near $0.49 M.

## 19. Robustness suite (final code, density mode)
tools/robustness_suite.py places each object with general rules (clear of hangar structure, robots
plan their own collision-free routes). Columns: found by the survey / 3 mm / 10 mm coverage / simulated
minutes / collisions / robot stops (skipped). All 18 runs: object found, 0 collisions.

| case | full11 (11 RTC360) | lean7m (7 RTC360) | lean5 (5 RTC360) |
|---|---|---|---|
| corner SW, 1.2 m part, ~1.4 m from both walls | yes / 69.7 / 71.5 / 9.8 / 0 / 11 | yes / 65.4 / 70.0 / 6.3 / 0 / 9 (2) | yes / 68.3 / 70.7 / 8.0 / 0 / 9 |
| corner NW, 0.4 m part, ~1.5 m from both walls | yes / 34.1 / 50.7 / 7.4 / 0 / 5 | yes / 34.6 / 51.7 / 7.4 / 0 / 5 | yes / 25.9 / 31.0 / 5.0 / 0 / 3 |
| under 6 m catwalk by the stair tower, 0.4 m | yes / 50.8 / 57.5 / 7.3 / 0 / 5 | yes / 50.9 / 57.6 / 7.2 / 0 / 5 | yes / 32.2 / 49.1 / 7.3 / 0 / 6 (1) |
| upside down, 1.2 m | yes / 74.2 / 77.2 / 13.1 / 0 / 13 | yes / 74.7 / 77.7 / 10.4 / 0 / 12 | yes / 74.7 / 77.4 / 10.5 / 0 / 12 |
| tilted 35/15 degrees, 0.6 m | yes / 98.5 / 99.6 / 7.0 / 0 / 8 | yes / 98.0 / 99.4 / 7.2 / 0 / 8 | yes / 97.9 / 99.3 / 6.9 / 0 / 8 |
| 8 m stand-in off centre, rotated 37 degrees | yes / 97.0 / 98.8 / 13.2 / 0 / 13 | yes / 98.4 / 99.2 / 14.8 / 0 / 15 | yes / 98.5 / 99.5 / 13.1 / 0 / 13 |
| 787 (section 13) | 94.6 / 99.6 / 44.0 min | 96.03 / 99.73 / 42.9 min | 96.4 / 99.7 / 43.6 min |

Small parts score low at 3 mm for physical reasons, not planning ones: the face on the floor is never
visible, and faces 1.5 m from a wall can only be seen at a grazing angle (no robot fits in the gap).
lean5 drops 9-19 points on the two small parts in the hard spots; lean7m matches full11 except about
4 points on the SW corner part (no corner unit looking down on it).

## 20. Questions a judge might ask
**Does the planner ever see the object STL?** No. Only `sim/` (the pretend real world) and `eval/`
(scoring, after the run) open it. `tests/test_separation.py` checks the planner's imports and API calls,
and runs a real job while watching every file open; it fails if the object file is touched.

**How do you know where each scan was taken?** Not from odometry. Each scan starts from the commanded
pose plus realistic error (robot arrival about 3-4 cm and 2 degrees, crane about 2 cm, catwalk brackets
5 mm), then we fit 200 mm surveyed spheres seen in that scan and solve the pose. Estimated-vs-true error
is logged for every scan: about 0.3 mm on average, under 0.7 mm worst case, on the 787.

**Why is 3 mm coverage not 100 %?** Three reasons. (1) Surfaces resting on the floor (tyre contact,
the underside of a part lying flat) cannot be seen by any scanner, and returns within 3 cm of the floor
are dropped so the floor is not mistaken for the object; on a small part lying flat that alone is about
a quarter of its area. (2) Faces jammed against a wall or in a corner can only be seen from far away at a
grazing angle, because a robot cannot fit between the part and the wall. (3) Point spacing: the RTC360's
finest setting is 3 mm at 10 m, so far surfaces get wider spacing; we fix that with closer and repeated
views where the cloud is thin.

**Why so many scanners? Isn't it expensive?** We cut from 11 to 7 RTC360s (section 18). The 4 catwalk
scanners left make the whole 80 x 72 m floor reliably searchable from minute one (98.8 % of the floor
seen well enough to find a 0.3 m part, 94.9 % seen by two scanners), for any object size and position,
with no driving. The robots and the crane then do the close-up work. Going to 5 scanners saves another
$165k but leaves about 10 % of the floor where a small part could be missed, and a missed part scores zero.

**How did you pick the layout?** By robustness across a suite of placements (two corners 1-2 m from the
walls, under the 6 m catwalk by the stair tower, upside down, tilted, an 8 m part off centre at a random
rotation), by how much of the floor each layout can search, then by the 787 and cost. Not by the 787
alone: on the 787 the lean layouts are as good as the full one.

**Could you use cheaper scanners?** A BLK360 or a lidar puck is cheaper but noisier (several mm to cm).
3 mm scoring needs survey-grade points; the RTC360 is the cheapest scanner we found that keeps
point noise around 1-2 mm at the ranges we use.

**Why does the crane carry a scanner? Is that realistic?** Overhead cranes are built to travel the whole
hangar. A scanner on a rigid bracket under the trolley gives the only close top-down view of wings and
fuselage. It is registered to the same spheres, so its pose is as good as the others'.

**Why not voxelize to make the file small?** Coarse voxels destroy 3 mm coverage (GMR's 3 cm voxel gave
0.13 %). We average within 2.5 mm voxels, which costs 0.15 points of coverage; see section 14.

**What happens if a robot can't get somewhere?** It only drives over floor a laser has seen to be clear,
keeps 1 m from the object and away from the other robot. If corner floor sits in a catwalk scanner's blind
cone it may cross unscanned floor with 0.2 m extra clearance (the hangar is known from its STL, the object
from our scans). Candidate stops are kept only if a robot can actually drive there; if a chosen stop is blocked when the
robot gets its turn, it uses the nearest reachable floor within 1.5 m, or waits for the other robot to
finish its drive. Anything still unreachable is skipped and logged. Every collision check is counted in
run_log.json and shown in the viewer.

**How long does it take?** Simulated time (what the hardware would take) and computer time are both in
the benchmark tables. Scanners, crane and robots work at the same time; time includes driving, crane
moves, settle, scanning and charging.

**What is assumed rather than from a datasheet?** MiR250 turn rate, crane speeds and settle time, and the
noise derating factor (1.25 on top of the RTC360 accuracy figures, on purpose not best case). Everything
else in config/system.yaml has a source.

## 21. Comparison: what 20 devices buy (max20, cost no object)
Not the submission: lean7m is. This answers "if cost did not matter, what would you build?" within the
brief's limit of 20 perception sensors, counted conservatively (each RTC360 and each MiR250 base is one
device; passive spheres are not): 16 RTC360 + 4 MiR250 = 20.

- 8 catwalk RTC360 (4 at 12 m corners, 4 at 6 m mid-walls), 1 on the crane trolley.
- 3 RTC360 on low wall brackets (2.0 m, 0.6 m off both walls) in the NW, SW and SE corners. Why corners:
  tools/max20_design.py scores every wall spot by how much of the 1-3 m floor band along the walls it lets us
  see from the wall side (the side no robot can reach). Each low unit only helps about 3 % of that band, so
  3 units cannot cover the walls; corners are the worst-served floor (two walls, robots reach only one
  quarter around a part), and the NE corner is the stair tower.
- 4 robots with RTC360s (docks in the two south corners and at the west and east mid-walls).
- A closer-range, more accurate sensor (structured-light camera on a robot arm) was considered but not
  simulated: our simulator models terrestrial laser scanners only, and adding a camera model honestly needs
  its own projection, field-of-view and noise model from a datasheet. Not done.

| | full11 | lean7m (submission) | lean5 | max20 |
|---|---|---|---|---|
| devices (RTC360 + MiR250) | 11 + 2 | 7 + 2 | 5 + 2 | 16 + 4 |
| floor searchable (>= 1 / >= 2 scanners) | 99.6 / 98.8 % | 98.8 / 94.9 % | 89.8 / 39.8 % | 99.7 / 99.3 % |
| corner SW 1.2 m (3 mm / 10 mm, sim min) | 69.7 / 71.5, 9.8 | 65.4 / 70.0, 6.3 | 68.3 / 70.7, 8.0 | 71.6 / 74.0, 6.3 |
| corner NW 0.4 m | 34.1 / 50.7, 7.4 | 34.6 / 51.7, 7.4 | 25.9 / 31.0, 5.0 | **53.9 / 69.4**, 7.4 |
| under catwalk by stairs 0.4 m | 50.8 / 57.5, 7.3 | 50.9 / 57.6, 7.2 | 32.2 / 49.1, 7.3 | 50.6 / 56.8, 5.5 |
| upside down 1.2 m | 74.2 / 77.2, 13.1 | 74.7 / 77.7, 10.4 | 74.7 / 77.4, 10.5 | 74.6 / 77.6, 7.2 |
| tilted 0.6 m | 98.5 / 99.6, 7.0 | 98.0 / 99.4, 7.2 | 97.9 / 99.3, 6.9 | 97.7 / 99.1, 6.2 |
| 8 m stand-in off centre | 97.0 / 98.8, 13.2 | 98.4 / 99.2, 14.8 | 98.5 / 99.5, 13.1 | 97.7 / 99.3, 9.2 |
| 787 (3 / 10 / 100 mm, sim min) | 94.6 / 99.6 / 99.9, 44.0 | 96.03 / 99.73 / 99.96, 42.9 (42:52); RMS 1.51 mm; pose 0.29 / 0.72 mm; 854.6 s; 434 girder checks; 0 collisions | 96.4 / 99.7 / 99.9, 43.6 | 96.9 / 99.7 / 100.0, 43.3 |
| BOM new / certified used | $1.13 M / $0.65 M | $0.79 M / $0.43 M | $0.63 M / $0.41 M | $1.70 M / $0.88 M |

All runs: object found, 0 collisions. What 13 more devices buy over lean7m: much better small parts in a
corner that has a low unit (NW +19 points at 3 mm), and shorter simulated time with 4 robots. They do not
fix parts under the catwalk by the stair tower or the face resting on the floor, and on large objects
coverage is the same. That is why we submit lean7m.

## 22. Final comparison and decision (locked 16 Dec 2026)
**Daniel locked lean7m (7 RTC360 + 2 MiR250 = 9 devices) as the submission layout.** crane4 was
rejected: same coverage, 1.5-2x the simulated time, and about the same cost once used scanners are bought.

Devices are counted as in section 21 (each RTC360 and each MiR250 base is one; passive spheres are not).
Each suite cell shows 3 mm % / 10 mm % / simulated minutes. All suite runs found the object with 0 collisions.

| | lean5 | **lean7m (final)** | crane4 | crane4_norobot | full11 | max20 |
|---|---|---|---|---|---|---|
| devices | 5 + 2 = 7 | **7 + 2 = 9** | 9 + 1 = 10 | 10 + 0 = 10 | 11 + 2 = 13 | 16 + 4 = 20 |
| floor searchable, >=1 / >=2 scanners | 89.8 / 39.8 % | **98.8 / 94.9 %** | 99.1 / 97.3 % | 99.7 / 98.5 % | 99.6 / 98.8 % | 99.7 / 99.3 % |
| corner SW 1.2 m | 68.3 / 70.7 / 8.0 | **65.4 / 70.0 / 6.3** | 69.5 / 71.3 / 15.5 | 42.5 / 65.3 / 8.0 | 69.7 / 71.5 / 9.8 | 71.6 / 74.0 / 6.3 |
| corner NW 0.4 m | 25.9 / 31.0 / 5.0 | **34.6 / 51.7 / 7.4** | 34.8 / 51.0 / 7.4 | 28.8 / 49.7 / 7.4 | 34.1 / 50.7 / 7.4 | 53.9 / 69.4 / 7.4 |
| under catwalk by stairs 0.4 m | 32.2 / 49.1 / 7.3 | **50.9 / 57.6 / 7.2** | 50.7 / 57.1 / 11.4 | 4.2 / 36.6 / 2.1 | 50.8 / 57.5 / 7.3 | 50.6 / 56.8 / 5.5 |
| upside down 1.2 m | 74.7 / 77.4 / 10.5 | **74.7 / 77.7 / 10.4** | 75.0 / 77.9 / 20.1 | 44.7 / 70.3 / 7.2 | 74.2 / 77.2 / 13.1 | 74.6 / 77.6 / 7.2 |
| tilted 0.6 m | 97.9 / 99.3 / 6.9 | **98.0 / 99.4 / 7.2** | 98.2 / 99.3 / 12.6 | 54.5 / 94.2 / 6.2 | 98.5 / 99.6 / 7.0 | 97.7 / 99.1 / 6.2 |
| 8 m stand-in off centre | 98.5 / 99.5 / 13.1 | **98.4 / 99.2 / 14.8** | 97.7 / 98.9 / 23.2 | 53.5 / 69.9 / 6.8 | 97.0 / 98.8 / 13.2 | 97.7 / 99.3 / 9.2 |
| 787, 3 / 10 / 100 mm | 96.4 / 99.7 / 99.9 | **96.03 / 99.73 / 99.96; RMS 1.51 mm; pose 0.29 / 0.72 mm; 854.6 s; 434 girder checks; 0 collisions** | not completed (stopped at 37 sim min, still in density round) | not run | 94.6 / 99.6 / 99.9 | 96.9 / 99.7 / 100.0 |
| 787 simulated time | 43.6 min | **42.9 min (42:52)** | > 37 min | - | 44.0 min | 43.3 min |
| BOM, new RTC360s | about $0.62 M (est.) | **$0.79 M** | $0.89 M | $0.90 M | $1.13 M | $1.70 M |
| BOM, Leica certified used RTC360s | about $0.37 M (est.) | **$0.43 M** | $0.43 M | $0.39 M | about $0.57 M (est.) | $0.88 M |

Costs: /workspace/graymatter/bom (bom_draft.csv is lean7m; comparison CSVs for crane4, crane4_norobot and
max20). "est." = derived from the lean7m lines by removing or adding scanners, not a separate CSV. Certified
used = Leica CPEC RTC360 with a recent calibration certificate and 1-year warranty, EUR 29,695 + tax each.
lean7m BOM: $788,441 new (range $616,025–$903,916) and $430,381 with Leica certified pre-owned scanners (range $303,150–$538,681). Integration labour is excluded, and there is no GMR software licence line.

Why lean7m: it is within about a point of full11 and crane4 on every case, searches 98.8 % of the floor,
and is the cheapest layout that does not lose small parts in hard spots (lean5 drops 9-19 points there).
crane4's three bridge scanners add almost nothing that the hook scanner and catwalks do not already see, and
with one robot every close-up stop is serial. Without a robot (crane4_norobot) small parts fail, because
nothing gets close. max20 shows the ceiling: 20 devices buy much better corner parts where a low unit sits and
shorter runs on small objects, for about twice the cost, with the same 787 result.

Code from these experiments stays (all layouts can be picked with --layout): the crane now moves all of its
scanners together on one clock, and up to 4 robots are supported. The crane's own girder moves with the hook
(`common/crane_geom.py`) and is collision-checked against the object on every bridge move: 434 checks and 0 collisions
on the final 787 run (section 23).

## 23. Runtime work and moving crane girder (16 Dec 2026, evening)

**Goal:** the 787 computer time toward the brief's 20-minute target, losing at most 0.5 point of 3 mm coverage. General changes only. The planner still never reads the object STL.

**Baseline profile** (787, lean7m, density, pre-change code, uncontended, under cProfile): 1873 s of computer time excluding scoring. The main costs were: filing points into tiles with np.unique(axis=0), 617 s; the sphere k-d tree test, 246 s; the final merge, 243 s; ray casting, 181 s; ICP, 110 s; density.add, 100 s; pose transforms and beam directions, 100 s.

**Per-change A/B** (mid-size stand-in off centre, lean7m density, uncontended, each run against the previous one):

| change | computer s before -> after | 3 mm % before -> after | kept? |
|---|---|---|---|
| 25 cm lower-bound distance grid for the hangar test, plus a sphere-test prefilter | 248.9 -> 226.8 | 98.36 -> 98.10 (*) | yes |
| per-scan 2.5 mm voxel average (sum/count), weighted final merge | 227.8 -> 172.3 | 98.11 -> 98.07 | yes |
| sphere-search retry fix (below), measured with the voxel average on | 183.9 | 98.66, pose max 0.45 mm | yes (bug fix) |
| 3 worker threads filter scans while beams are read | 183.9 -> 168.1 | 98.66 -> 98.64 (identical cloud) | yes |
| crop each scan to the found object box (+max(1 m, 25 %)) | 168.1 -> 179.3 | 98.64 -> 98.65 | no: slower, because the hangar test is already cheap; option kept, off |
| float32 noise and first-order angle noise (no trig) | 183.9 -> 178.2 (sim noise 23.1 -> 19.0) | 98.66 -> 98.30 | no: within the rule, but the gain is small and it changes the simulator noise model; option kept, off |

(*) That run had a 0.5 m pose error on one robot stop. See the fix below.

**Bug found and fixed:** at one robot stop near the north wall, ICP slid 0.5 m sideways, so no spheres were found where the slid pose predicted them, and the stop kept the bad ICP pose (1.2 M ghost points, RMS 4.85 mm). Now, if the ICP pose finds fewer than 4 spheres, the planner searches again using the ICP heading with the odometry position, with an 8 cm wider window, then with odometry alone. After the fix, pose error is 0.32 mean / 0.45 max mm, and the RMS is 1.34 mm.

**Final 787** (lean7m density, final code, nothing else running): 96.03 / 99.73 / 99.96 % within 3 / 10 / 100 mm; RMS 1.51 mm; 42.9 simulated min; **854.6 s (14.2 min) computer time, against 1873 s before** (1063 s including evaluation-only scoring); 386.2 M points; 4.63 GB PLY; 0 collisions (434 girder checks); pose error 0.29 mean / 0.72 max mm.

Remaining costs (thread-summed, so they overlap): beam reading (sim cast plus noise), 336 s; transform and hangar filter, 314 s; per-scan voxel average, 160 s; final merge, 151 s; registration, 149 s; density.add, 90 s.

**Future options, not done:** registering separate stops in parallel processes (it needs the sim's capture state shared across processes); downsampling more before ICP; the crop and fast-noise options above.

**Moving crane girder:** the crane bridge triangles are split out of the hangar STL (common/crane_geom.py: every corner within 2.6 m of the parking line, z 19.2–26 m). The simulator re-places them at the bridge position recorded at each scan's start, so scans see the girder where it really is. The planner's map does the same, from the moves it commanded. Each bridge move checks the girder against the object every 0.5 m (counter girder_vs_object); a hit is logged as a CRANE_BRIDGE collision. The replay viewer draws the girder at its position over time. Tests: tests/test_crane_girder.py (the girder moves in ray casts; a 21.6 m post under the bridge path is flagged). Headless viewer check: the girder offset follows the run's bridge history (0 -> -10.47 -> -8.62 m) with no page errors.
