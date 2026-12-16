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
* **Crane hook scanner (inverted)**: the only view that looks straight down on the middle of
  the hangar. The crane stays parked; see open issue below.
* **Alternatives**: a carriage riding the catwalk rail (more viewpoints from the same mount,
  same pose quality if registered to spheres), and moving the crane bridge/trolley. Both are
  good phase-2 upgrades. In the supplied hangar STL the crane is merged into the same mesh
  piece as the inner walls, so moving it in the sim would mean cutting the mesh; we kept it
  parked to stay faithful to the model.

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
(sim side only, 2 cm), and robot vs robot (0.98 m centre distance). Collisions are logged to
`run_log.json`. The planner avoids them by planning only through seen-free floor, blocking a
1.6 m disc around the other robot, and skipping/deferring stops it cannot reach safely.
An early run found AMR_B's dock inside the stair tower footprint (2 hangar collisions); the dock was
moved and hangar structure below 2.5 m is now treated as a floor obstacle. Current runs: 0 collisions.

## 7. Time model
Simulated time = drive (trapezoid: 1.2 m/s cruise, 0.5 m/s², ASSUMPTION) + turns (60°/s, ASSUMPTION)
+ 3 s settle + scan time (RTC360 high 102 s / medium 51 s / low 26 s, ASSUMPTION from Leica's
"under 2 min full dome") + charging. Fixed scanners and both robots run at the same time; total time is
the latest agent clock. Batteries: MiR250 13 h run, charge 1:16 of run time; RTC360 GEB361 4 h run,
3 h charge (ASSUMPTION). Charging happens in place (simplification; a real robot drives to its dock).

## 8. Output density and size
Every scan is cleaned as it arrives (hangar and spheres removed, range-capped: 45 m fixed, 20 m mobile),
written to 4 m tiles on disk, and merged per tile at 1.5 mm (first point per voxel). Memory stays
around 1.6 GB even for the 787. The trade-off is file size: the 787 practice PLY is about 84 M points
(1.1 GB). Full mode is denser and bigger.

## 9. Practice vs full mode
Practice reads at most 6 M object beams per capture (enough for about 92 % within 10 mm on the 787 in ~7
minutes of computer time). Full mode reads up to 60 M beams, a finer registration step, and 60 robot stops,
for better 3 mm coverage at the cost of computer time and output size.

## 10. Values to verify before the BOM is final
* RTC360 scan time per resolution setting and GEB361 charge time.
* MiR250 acceleration and turn rate (only max speed is in the public datasheet).
* Prices: from public quotes / resellers, to be listed with source links in the BOM (format: GMR sample BOM).

## 11. Real product meshes for the viewer (Rule 16, phase 2)
* MiR250: the community `mir_robot` ROS package (DFKI-NI on GitHub) has robot description meshes; check its license (BSD-style) before reuse.
* RTC360: a free Sketchfab model exists (check its license); paid models on TurboSquid / 3dmodels.org.
* Spheres and tripods: trivial to model ourselves.
