"""The autonomy, start to finish.

Inputs : the hangar STL path, our config, and a ScanAPI (the hardware).
Output : one stitched PLY of the object in the hangar frame.

Order of work
  1. SURVEY  - every fixed scanner (catwalks) and the crane scanner (parked)
               take a quick low-resolution dome scan at the same time. Returns
               that are not hangar and not our spheres are the object. This finds
               the object anywhere on the 80 x 72 m floor without driving.
  2. SIZE UP - a light 15 cm sketch of the object; its size sets all spacings.
  3. FIXED FINE SCANS - every fixed scanner re-scans at high resolution and
               solves its pose from the surveyed spheres. We only process the
               beams that point at the object ("object tiles").
  4. PASS 1  - next-best-view: the crane picks stops over the object (tops),
               the robots pick floor stops (sides and undersides). Crane and
               robots work at the same time.
  5. DENSITY ROUNDS - we measure where our own cloud is still thin, and send
               extra crane / robot scans only there (reading only those beams).
  6. MERGE   - tiles are merged (voxel average) and written to one PLY.
"""
import os
import time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from common import crane_geom
from common.timing import timed
import open3d as o3d
from scipy.spatial import cKDTree

from common.geometry import apply, inverse, to_az_el, angle_window
from planner.hangar_map import HangarMap
from planner.registration import register_capture
from planner.cloud_store import TiledCloudStore, voxel_reduce
from planner.occupancy import FloorMap
from planner.density import DensityTracker, side_density
from planner import search

TILE_DEG = 1.5          # size of the angle tiles used to pick "beams that point at the object"


def _as_cloud(P, N=None):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(P, float)))
    if N is not None:
        pc.normals = o3d.utility.Vector3dVector(np.asarray(N, float))
    return pc


class Planner:
    def __init__(self, hangar_stl, cfg, mode, api, work_dir, log=print):
        self.cfg = cfg
        self.mode_name = mode
        self.mode = cfg["modes"][mode]
        self.api = api
        self.log = log
        self.hmap = HangarMap(hangar_stl, cfg)
        # Speed options (mode settings; env GMR_<NAME>=0/1/N overrides, for A/B timing).
        def opt(name, default):
            v = os.environ.get("GMR_" + name.upper())
            return type(default)(int(v)) if v is not None else type(default)(self.mode.get(name, default))
        self.opt_prereduce = opt("prereduce", True) and self.mode.get("merge_method", "first") == "mean" \
            and not self.mode.get("keep_raw", False)
        self.opt_workers = opt("process_workers", 3)
        self.opt_crop = opt("crop_to_object", False)
        self.obj_box = None
        self.store = TiledCloudStore(work_dir, self.mode["merge_voxel_m"] if self.opt_prereduce else None)
        self.hmap._build_grid()
        self.pool = ThreadPoolExecutor(self.opt_workers) if self.opt_workers > 0 else None
        self.density = DensityTracker()
        self.work_dir = work_dir
        pl = cfg["planning"]
        self.floor = FloorMap(pl["grid_cell_m"], pl["wall_margin_m"])
        # Hangar structures near the floor (e.g. the stair tower) are obstacles too.
        ref = np.asarray(self.hmap.reference.points)
        self.floor.add_object(ref[(ref[:, 2] > 0.05) & (ref[:, 2] < 2.5)])
        self.sensors = api.list_sensors()
        self.sensor_names = list(self.sensors.keys())
        self.scanner = cfg["scanner_models"]["RTC360"]
        self.captures = []                      # what we did, with our estimated poses
        self.model = None
        self.events = []
        self.target = float(self.mode.get("target_density_pts_m2", 60000))
        self.last_drive = {}                     # robot -> (route it last drove, time it finished)
        px = crane_geom.park_x(cfg)
        self.crane_hist = [(0.0, 0.0, px, px)]   # bridge moves we commanded: (t_start, t_end, x_from, x_to)
        self.cap_crane_x = {}                    # capture id -> bridge x during that scan

    def _capture(self, sid, setting, start_time=None):
        t0 = self.api.clock[sid] if start_time is None else max(self.api.clock[sid], start_time)
        cid = self.api.capture(sid, setting, start_time=start_time)
        self.cap_crane_x[cid] = crane_geom.x_at(self.crane_hist, t0)
        return cid

    def _use_capture(self, cid):
        self.hmap.set_crane_x(self.cap_crane_x.get(cid, self.crane_hist[0][2]))

    # ------------------------------------------------------------ helpers
    def _el_limits(self, sensor_id):
        m = self.sensors[sensor_id]["mount"]
        return tuple(self.scanner["elevation_upright_deg" if m == "upright" else "elevation_inverted_deg"])

    def _step(self, setting):
        return self.scanner["resolution_settings"][setting]["step_deg"]

    def _keep_range(self, sid):
        k = self.sensors[sid]["kind"]
        return self.cfg["planning"]["keep_range_m"]["mobile" if k == "mobile" else "fixed"]

    def _register(self, sensor_id, cid, T0, setting, use_spheres=True):
        with timed("register (sparse read + ICP + spheres)"):
            return self._register_inner(sensor_id, cid, T0, setting, use_spheres)

    def _register_inner(self, sensor_id, cid, T0, setting, use_spheres=True):
        self._use_capture(cid)
        T, info, sparse_world = register_capture(
            self.api, cid, T0, self.hmap, self._el_limits(sensor_id),
            self.mode["registration_step_deg"], self._step(setting), use_spheres)
        self.captures.append(dict(capture=cid, sensor=sensor_id, setting=setting, T_est=T, **info))
        # Use the sparse beams to update the floor map: floor returns = clear floor.
        d = self.hmap.distance(sparse_world)
        floor_pts = sparse_world[(np.abs(sparse_world[:, 2]) < 0.05) & (d < 0.03)]
        self.floor.add_floor(floor_pts)
        obj = sparse_world[d > self.cfg["planning"]["object_gap_m"]]
        obj = obj[~self.hmap.near_sphere(obj)]
        self.floor.add_object(obj)
        return T, info

    def _process(self, chunks, sid, T, keep_range):
        """Scanner-frame points -> hangar frame -> keep only object returns -> disk.

        A return is called "object" if it is more than 3 cm from every hangar
        surface, is not on one of our spheres, and is within the trusted range.
        """
        return self._commit(self._compute(chunks, T, keep_range), sid, T)

    def _compute(self, chunks, T, keep_range):
        """The heavy, side-effect-free part of _process (safe to run on a worker thread)."""
        with timed("process: transform + hangar filter"):
            pts = np.vstack(chunks)
            pts = pts[np.einsum("ij,ij->i", pts, pts) < keep_range * keep_range]
            if len(pts) == 0:
                return None
            w = apply(T, pts.astype(np.float64))
            if self.obj_box is not None:
                lo, hi = self.obj_box
                w = w[(w >= lo).all(1) & (w <= hi).all(1)]
            obj = w[self.hmap.farther_than(w, self.cfg["planning"]["object_gap_m"])]
        if self.opt_prereduce:
            with timed("process: per-scan voxel average"):
                keys, means, cnt = voxel_reduce(obj, self.mode["merge_voxel_m"])
            with timed("process: sphere filter"):
                keep = ~self.hmap.near_sphere(means)
            return ("v", keys[keep], means[keep], cnt[keep])
        with timed("process: sphere filter"):
            obj = obj[~self.hmap.near_sphere(obj)]
        return ("p", obj)

    def _commit(self, res, sid, T):
        if res is None:
            return 0
        if res[0] == "v":
            _, keys, means, cnt = res
            with timed("store.add"):
                self.store.add_reduced(keys, means, cnt)
            with timed("density.add"):
                self.density.add(means, T[:3, 3], weights=cnt)
            self.floor.add_object(means[::20])
            return int(cnt.sum())
        obj = res[1]
        with timed("store.add"):
            self.store.add(obj.astype(np.float32), self.sensor_names.index(sid))
        with timed("density.add"):
            self.density.add(obj, T[:3, 3])
        self.floor.add_object(obj[::50])
        return len(obj)

    def _windows(self, T, pts_world, el_limits, setting):
        """Which beams to read, as a list of angle windows, and at what step.

        'window' reader (phase 1): one rectangle around all target points.
        'tiles' reader (phase 2): only the 1.5 x 1.5 degree tiles that contain
        target points (plus a one-tile border). On a 787 seen from a robot this
        skips most of the dome (floor, roof, walls), so we can afford the
        scanner's full native beam density on the object itself.
        The step is the real step for the setting, made coarser only if this
        mode's computer budget (beams per capture) would be exceeded.
        """
        local = apply(inverse(T), pts_world)
        az, el, _ = to_az_el(local)
        native = self._step(setting)
        budget = getattr(self, "_budget", None) or self.mode["max_object_rays_per_capture"]
        if self.mode.get("beam_reader", "window") == "window":
            (a0, a1), (e0, e1) = angle_window(az, el, margin_deg=1.0)
            e0, e1 = max(e0, el_limits[0]), min(e1, el_limits[1])
            area = max(a1 - a0, 0.1) * max(e1 - e0, 0.1)
            return [((a0, a1), (e0, e1))], float(max(native, np.sqrt(area / budget)))
        ia = np.floor((az + 180) / TILE_DEG).astype(int)
        ie = np.floor((el + 90) / TILE_DEG).astype(int)
        na, ne = int(np.ceil(360 / TILE_DEG)), int(np.ceil(180 / TILE_DEG))
        occ = np.zeros((na, ne), bool)
        occ[ia % na, np.clip(ie, 0, ne - 1)] = True
        # Border around the target tiles, in METRES not tiles: our sketch of a
        # small object (or a thin patch) can miss its edges, and at 1.5 m range one
        # tile is only 4 cm. Margin = max(0.3 m, 25 % of the object size), seen
        # from the median target range, and at least one tile (azimuth wraps around).
        rng_med = float(np.median(np.linalg.norm(local, axis=1)))
        margin_m = float(np.clip(0.25 * getattr(self, "size_m", 1.0), 0.3, 1.0))
        k = max(1, int(np.ceil(np.degrees(np.arctan2(margin_m, max(rng_med, 0.5))) / TILE_DEG)))
        grow = occ.copy()
        for _ in range(k):
            g = grow.copy()
            for da in (-1, 0, 1):
                for de in (-1, 0, 1):
                    g |= np.roll(np.roll(grow, da, 0), de, 1)
            grow = g
        wins, area = [], 0.0
        for j in range(ne):
            e0 = -90 + j * TILE_DEG
            e1 = e0 + TILE_DEG
            e0, e1 = max(e0, el_limits[0]), min(e1, el_limits[1])
            if e1 <= e0:
                continue
            col = grow[:, j]
            if not col.any():
                continue
            edges = np.flatnonzero(np.diff(np.r_[0, col.astype(int), 0]))
            for s, t in zip(edges[::2], edges[1::2]):
                a0, a1 = -180 + s * TILE_DEG, -180 + t * TILE_DEG
                wins.append(((a0, a1), (e0, e1)))
                area += (a1 - a0) * (e1 - e0)
        step = float(max(native, np.sqrt(area / budget)))
        # windows touch: read each one's upper elevation edge exclusive so no beam is read twice
        wins = [((a0, a1), (e0, e1 - 0.5 * step)) for (a0, a1), (e0, e1) in wins]
        return wins, step

    def _read(self, cid, sid, T, targets, setting):
        """Read the beams that point at 'targets' and keep the object points."""
        rng = self._keep_range(sid)
        near = targets[np.linalg.norm(targets - T[:3, 3], axis=1) < rng] if len(targets) else targets
        if len(near) == 0:
            return 0, 0.0
        wins, step = self._windows(T, near, self._el_limits(sid), setting)
        self._use_capture(cid)
        kept, buf, nb, pending = 0, [], 0, []

        def flush(buf):
            nonlocal kept
            if self.pool is None:
                kept += self._process(buf, sid, T, rng)
                return
            # heavy filtering runs on worker threads while we keep reading beams
            pending.append(self.pool.submit(self._compute, buf, T, rng))
            while len(pending) > self.opt_workers or (pending and pending[0].done()):
                kept += self._commit(pending.pop(0).result(), sid, T)

        it_t = time.perf_counter()
        for az, el in wins:
            for chunk in self.api.rays(cid, step, az, el):
                buf.append(chunk)
                nb += len(chunk)
                if nb > 3_000_000:
                    self._t_rays += time.perf_counter() - it_t
                    flush(buf)
                    it_t = time.perf_counter()
                    buf, nb = [], 0
        self._t_rays += time.perf_counter() - it_t
        if buf:
            flush(buf)
        while pending:
            kept += self._commit(pending.pop(0).result(), sid, T)
        return kept, step

    def _planning_model(self, min_count=20):
        """What the planner believes the object looks like right now, and how
        'done' each face is: (P, N, acc) with acc in [0, 1] per (+side, -side).
        Built from our own measured points, plus survey sketch points the fine
        scans have not reached yet (counted as 'not done')."""
        P, N, C = self.density.model(min_count)
        acc = np.minimum(1.0, side_density(N, C) / self.target) if len(P) else np.zeros((0, 2))
        S = np.asarray(self.sketch.points)
        if len(P):
            d, _ = cKDTree(P).query(S, k=1)
            extra = d > 0.25
        else:
            extra = np.ones(len(S), bool)
        if extra.any():
            P = np.vstack([P, S[extra]])
            N = np.vstack([N, np.asarray(self.sketch.normals)[extra]])
            acc = np.vstack([acc, np.zeros((int(extra.sum()), 2))])
        return P, N, acc

    # ------------------------------------------------------------ main run
    def run(self):
        t_wall = time.time()
        self._t_rays = 0.0
        fixed = [k for k, v in self.sensors.items() if v["kind"] == "fixed"]
        cranes = [k for k, v in self.sensors.items() if v["kind"] == "crane"]
        mobile = [k for k, v in self.sensors.items() if v["kind"] == "mobile"]
        static = fixed + cranes                 # everything that does not drive (crane starts parked)
        survey, fine = self.mode["survey_setting"], self.mode["fine_setting"]

        # 1. SURVEY with every static scanner at once ------------------------
        self.log("1/6 survey: %d static scanners take a low-resolution dome scan" % len(static))
        found, poses = [], {}
        for sid in static:
            cid = self._capture(sid, survey, start_time=0.0)
            T, info = self._register(sid, cid, self.sensors[sid]["nominal"], survey, use_spheres=False)
            poses[sid] = T
            el = self._el_limits(sid)
            read_step = max(self._step(survey), self.mode.get("survey_read_step_deg", 0.0))
            for chunk in self.api.rays(cid, read_step, (-180, 180), el):
                w = apply(T, chunk.astype(np.float64))
                cand = w[self.hmap.farther_than(w, 0.10)]
                found.append(cand[~self.hmap.near_sphere(cand, 0.15)])
                low = w[np.abs(w[:, 2]) < 0.05]
                self.floor.add_floor(low[self.hmap.distance(low) < 0.03])
        found = np.vstack(found) if found else np.zeros((0, 3))
        self.sketch = search.object_model(found)
        if self.sketch is None:
            raise RuntimeError("survey found no object")
        self.model = self.sketch
        lo, hi = search.extent(self.sketch)
        self.size_m = float(np.max(hi - lo))
        if self.opt_crop:
            # From now on, ignore returns far outside the object we found (they can only be hangar).
            m = max(1.0, 0.25 * self.size_m)
            self.obj_box = (lo - m, hi + m)
        self.floor.add_object(np.asarray(self.sketch.points))
        self.log("2/6 object found: x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f m (%d sketch points)"
                 % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], len(self.sketch.points)))
        t_survey_done = max(self.api.clock[s] for s in static)

        # 3. FIXED FINE SCANS ---------------------------------------------
        self.log("3/6 static scanners: high-resolution scans of the object")
        sketch_pts = np.asarray(self.sketch.points)
        for sid in static:
            if not (np.linalg.norm(sketch_pts - poses[sid][:3, 3], axis=1) < self._keep_range(sid)).any():
                self.log("   %-7s object out of range, no fine scan" % sid)
                continue
            cid = self._capture(sid, fine, start_time=t_survey_done)
            T, info = self._register(sid, cid, poses[sid], fine)
            n, step = self._read(cid, sid, T, sketch_pts, fine)
            self.log("   %-7s pose by %-28s object points %9d (beam step %.4f deg)" % (sid, info["method"], n, step))

        # 4. PASS 1: crane + robots, chosen by next-best-view ------------------
        top = self.cfg["mobile_scanners"]["robot_top_m"]
        self.robot_T = {r: self.sensors[r]["nominal"] for r in mobile}
        for r in mobile:
            self.floor.mark_free_disc(self.robot_T[r][:2, 3], 1.5)
            self.api.clock[r] = max(self.api.clock[r], t_survey_done)
        self.crane_T = {c: poses[c] for c in cranes}
        P, N, acc = self._planning_model()
        self.model = _as_cloud(P, N)
        crane_stops = self._choose_crane(cranes, P, N, acc, self.mode.get("crane_stops", 0))
        C, size_info = search.candidate_stations(self.model, self.floor, self.cfg, top)
        stations = self._choose_robot(C, P, N, acc, self.mode["max_amr_stations"])
        self.log("4/6 pass 1: object size %.1f m -> %d crane stops, %d of %d robot stops"
                 % (size_info["object_size_m"], len(crane_stops), len(stations), len(C)))
        self._run_crane(cranes, crane_stops, P, lambda: P)
        self._run_robots(mobile, stations, top, lambda: P)
        n_stops = len(stations) + len(crane_stops)

        # 5. DENSITY ROUNDS: scan again only where our cloud is still thin ------
        # Only the beams that point at thin patches are read, so we can afford the
        # scanner's full native density there (separate, larger beam budget).
        self._budget = self.mode.get("density_rays_per_capture")
        for rnd in range(int(self.mode.get("density_rounds", 0))):
            P, N, acc = self._planning_model()
            # A patch is "thin" if its best-seen face is still under 70 % of the target,
            # or if BOTH faces have been seen (a thin part like a wing tip) and one is thin.
            # (A face with no points at all is usually the inside of a closed body.)
            seen_both = acc.min(1) > 0
            thin = (acc.max(1) < 0.7) | (seen_both & (acc.min(1) < 0.7))
            self.model = _as_cloud(P, N)
            self.log("5/6 density round %d: %d of %d surface patches still thin (%.0f%%)"
                     % (rnd + 1, int(thin.sum()), len(P), 100.0 * thin.mean()))
            if thin.mean() < 0.02:
                break
            cs = self._choose_crane(cranes, P, N, acc, self.mode.get("density_extra_crane", 0))
            C2, _ = search.candidate_stations(self.model, self.floor, self.cfg, top, spacing_scale=0.6)
            st = self._choose_robot(C2, P, N, acc, self.mode.get("density_extra_amr", 0), sides=False)
            thin_pts = P[thin]
            self._run_crane(cranes, cs, P, lambda: thin_pts)
            self._run_robots(mobile, st, top, lambda: thin_pts)
            n_stops += len(cs) + len(st)

        # 6. MERGE -----------------------------------------------------------
        self.log("6/6 merging tiles")
        with timed("merge (final voxel average per tile)"):
            merged = self.store.merge(self.mode["merge_voxel_m"], self.mode.get("merge_method", "first"),
                                      keep_raw=self.mode.get("keep_raw", False))
        if self.pool is not None:
            self.pool.shutdown()
        from common import timing
        timing.TOTALS["read beams (sim ray cast + noise)"] = self._t_rays
        return dict(merged_files=merged, raw_points=self.store.raw_points,
                    stored_points=self.store.stored_points,
                    speed_options=dict(prereduce=self.opt_prereduce, process_workers=self.opt_workers,
                                       crop_to_object=self.opt_crop),
                    sim_time_s=max(self.api.clock.values()), wall_s=time.time() - t_wall,
                    size_info=size_info, stations=n_stops, events=self.events,
                    extent=[lo.tolist(), hi.tolist()])

    # ------------------------------------------------------------ crane
    def _choose_crane(self, cranes, P, N, acc, n):
        if not cranes or n <= 0:
            return []
        # The crane is slow and 13-19 m away, so it only pays off on big objects.
        # Size rule (same for every object): at most one crane stop per 60 m2 of
        # floor the object covers. 787: the mode's cap; 8 m object: 1-2; 1 m part: 1.
        footprint = float(np.ptp(P[:, 0]) * np.ptp(P[:, 1]))
        n = int(min(n, max(1, np.ceil(footprint / 60.0))))
        cand, _ = search.crane_candidates(P, self.cfg)
        unit = self.cfg["crane_scanner"]["units"][0]
        return search.choose_views(cand, P, N, acc, self._step(self.mode["fine_setting"]), unit["mount"],
                                   self.cfg["planning"]["keep_range_m"]["fixed"], self.target, n)

    def _run_crane(self, cranes, stops, P, targets_fn):
        if not cranes or not stops:
            return
        cid_name = cranes[0]
        fine = self.mode["fine_setting"]
        z = self.cfg["crane_scanner"]["units"][0]["z"]
        todo = list(stops)
        pos = self.crane_T[cid_name][:3, 3]
        while todo:                              # nearest stop next (the bridge is slow, so short moves)
            k = int(np.argmin([abs(s[0] - pos[0]) / 0.5 + abs(s[1] - pos[1]) / 0.33 for s in todo]))
            goal = todo.pop(k)
            if not search.crane_path_clear(pos, goal, P, z):
                self.events.append(dict(agent=cid_name, skipped_stop=[round(float(v), 2) for v in goal[:2]],
                                        reason="move would pass too close above the object"))
                continue
            t_before = max(self.api.clock[k] for k in cranes)
            T0 = self.api.move_crane(cid_name, goal[0], goal[1])
            pos = T0[:3, 3]
            unit = next(u for u in self.cfg["crane_scanner"]["units"] if u["id"] == cid_name)
            bx = float(T0[0, 3]) - unit.get("offset_x", 0.0)
            self.crane_hist.append((t_before, self.api.clock[cid_name] - self.cfg["crane_scanner"]["settle_s"],
                                    self.crane_hist[-1][3], bx))
            # every scanner on the crane moved with it: all of them scan at this stop
            for k in cranes:
                Tk0 = T0 if k == cid_name else self.api.crane_pose_reported(k)
                cid = self._capture(k, fine)
                T, info = self._register(k, cid, Tk0, fine)
                self.crane_T[k] = T
                n, step = self._read(cid, k, T, targets_fn(), fine)
                self.log("   %-6s stop (%6.1f,%6.1f) pose by %-18s spheres %3d  object pts %9d  t=%6.0fs"
                         % (k, T[0, 3], T[1, 3], info["method"], info["spheres_used"], n, self.api.clock[k]))

    # ------------------------------------------------------------ robots
    def _choose_robot(self, C, P, N, acc, n, sides=True):
        if len(C) == 0 or n <= 0:
            return []
        z = self.cfg["mobile_scanners"]["units"][0]["scanner_height_m"]
        C = self._reachable_only(C)
        if len(C) == 0:
            return []
        S = [np.array([c[0], c[1], z]) for c in C]
        chosen = search.choose_views(S, P, N, acc, self._step(self.mode["fine_setting"]), "upright",
                                     self.cfg["planning"]["amr_view_range_m"], self.target, n)
        centre = (P.min(0) + P.max(0)) / 2
        return search.add_missing_sides(chosen, S, centre, z) if sides else chosen

    def _run_robots(self, mobile, stations, top, targets_fn):
        fine = self.mode["fine_setting"]
        queues = self._split_and_order(stations, mobile, top)
        deferred = {r: 0 for r in mobile}
        while any(queues.values()):
            r = min((m for m in mobile if queues[m]), key=lambda m: self.api.clock[m])
            goal = queues[r][0]
            path = self._plan_path(r, goal[:2], mobile)
            busy_until = max([self.last_drive[o][1] for o in mobile if o != r and o in self.last_drive] + [0.0])
            if path is None and busy_until > self.api.clock[r]:
                self.api.clock[r] = busy_until        # wait for the other robot to finish its drive, then retry
                continue
            if path is None:
                queues[r].pop(0)
                if deferred[r] < 2 * len(stations) + 2 and len(queues[r]) > 0:
                    queues[r].append(goal)            # try again later, once more floor has been seen
                    deferred[r] += 1
                else:
                    self.events.append(dict(agent=r, skipped_stop=[round(float(v), 2) for v in goal[:2]],
                                            reason="no safe path"))
                continue
            queues[r].pop(0)
            if self._battery_check(r, path, mobile):
                path = self._plan_path(r, goal[:2], mobile)
                if path is None:
                    continue
            yaw = float(np.degrees(np.arctan2(goal[1] - path[-2][1], goal[0] - path[-2][0]))) if len(path) > 1 else 0.0
            start_xy = tuple(self.robot_T[r][:2, 3])
            T0 = self.api.drive(r, [tuple(p) for p in path], yaw)
            self.last_drive[r] = ([start_xy] + [tuple(p) for p in path], self.api.clock[r])
            cid = self._capture(r, fine)
            T, info = self._register(r, cid, T0, fine)
            self.api.set_localisation(r, T)
            self.robot_T[r] = T
            self.floor.mark_free_disc(T[:2, 3], 1.0)
            n, step = self._read(cid, r, T, targets_fn(), fine)
            self.log("   %-6s stop (%6.1f,%6.1f) pose by %-18s spheres %3d  object pts %9d  t=%6.0fs"
                     % (r, T[0, 3], T[1, 3], info["method"], info["spheres_used"], n, self.api.clock[r]))

    def _plan_path(self, r, goal_xy, mobile):
        top = self.cfg["mobile_scanners"]["robot_top_m"]
        others = [(self.robot_T[o][:2, 3], 1.6) for o in mobile if o != r]
        # The other robot may still be driving its last route while we set off:
        # keep clear of that whole route until it has finished driving.
        for o in mobile:
            if o == r or o not in self.last_drive:
                continue
            route, t_end = self.last_drive[o]
            if t_end > self.api.clock[r]:
                for a, b in zip(route[:-1], route[1:]):
                    n = max(2, int(np.linalg.norm(np.subtract(b, a)) / 0.5) + 1)
                    others += [(np.asarray(a) + f * (np.asarray(b) - np.asarray(a)), 1.6) for f in np.linspace(0, 1, n)]
        clr = self.cfg["planning"]["robot_clearance_m"]
        start = self.robot_T[r][:2, 3]
        safe = self._free_start(self.floor.safe_mask(top, clr, others), start)
        path = self.floor.path(safe, start, np.asarray(goal_xy, float))
        if path is None:
            # Fallback: corners right under a catwalk scanner sit in its blind cone,
            # so nobody has "seen" that floor. The hangar structure is known from its
            # STL and the object from our scans, so we allow unseen floor there, with
            # 0.2 m more clearance (the MiR250's own safety scanners also stop it).
            safe = self._free_start(self.floor.safe_mask(top, clr, others)
                                    | self.floor.safe_mask(top, clr + 0.2, others, require_seen=False), start)
            path = self.floor.path(safe, self.robot_T[r][:2, 3], np.asarray(goal_xy, float))
            if path is not None:
                self.events.append(dict(agent=r, note="path crosses floor not yet scanned (extra clearance)",
                                        goal=[round(float(v), 2) for v in goal_xy]))
        if path is None:
            # The exact stop cannot be reached (too close to a wall, shadowed floor, or
            # boxed in). Use the nearest reachable floor within 1.5 m instead of giving
            # up on that view altogether.
            for seen in (True, False):
                safe = self._free_start(self.floor.safe_mask(top, clr if seen else clr + 0.2, others,
                                                             require_seen=seen), start)
                alt = self._nearest_reachable(safe, self.robot_T[r][:2, 3], goal_xy, 1.5)
                if alt is not None:
                    path = self.floor.path(safe, self.robot_T[r][:2, 3], alt)
                    if path is not None:
                        self.events.append(dict(agent=r, note="stop moved to nearest reachable floor",
                                                goal=[round(float(v), 2) for v in goal_xy],
                                                moved_m=round(float(np.linalg.norm(alt - np.asarray(goal_xy))), 2)))
                        break
        return path

    def _reachable_only(self, C):
        """Keep candidate stops a robot can actually drive to (from any robot's
        current spot, allowing not-yet-scanned floor with extra clearance), so
        views are not wasted on spots wedged between the object and a wall."""
        from scipy import ndimage
        top = self.cfg["mobile_scanners"]["robot_top_m"]
        clr = self.cfg["planning"]["robot_clearance_m"]
        # same rule as path planning: seen floor at normal clearance, or not-yet-seen
        # floor with 0.2 m extra clearance
        safe = (self.floor.safe_mask(top, clr, [], require_seen=True)
                | self.floor.safe_mask(top, clr + 0.2, [], require_seen=False))
        for T in self.robot_T.values():
            safe = self._free_start(safe, T[:2, 3])
        lab, _ = ndimage.label(safe, structure=np.ones((3, 3), bool))
        keep_labels = set()
        for T in self.robot_T.values():
            i, j = (int(v) for v in self.floor.idx(T[:2, 3]))
            if lab[i, j] > 0:
                keep_labels.add(int(lab[i, j]))
        out = []
        for c in C:
            i, j = (int(v) for v in self.floor.idx(np.asarray(c[:2], float)))
            if 0 <= i < lab.shape[0] and 0 <= j < lab.shape[1] and int(lab[i, j]) in keep_labels:
                out.append(c)
        if len(out) < len(C):
            self.events.append(dict(note="candidate stops dropped as unreachable", dropped=len(C) - len(out), kept=len(out)))
        return out

    def _free_start(self, safe, xy, radius=0.8):
        """A robot that legally parked close to a wall or the object (inside the
        planning margin) must still be able to leave: open the cells within
        0.8 m of where it stands. Stops are >= 1 m from the object and the
        robot's own footprint already occupies that disc, so this cannot reach
        anything new."""
        safe = safe.copy()
        c = self.floor.cell
        i0, j0 = (int(v) for v in self.floor.idx(np.asarray(xy, float)))
        k = int(np.ceil(radius / c))
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                i, j = i0 + di, j0 + dj
                if 0 <= i < safe.shape[0] and 0 <= j < safe.shape[1] and (di * di + dj * dj) * c * c <= radius * radius:
                    safe[i, j] = True
        return safe

    def _nearest_reachable(self, safe, start_xy, goal_xy, radius):
        from scipy import ndimage
        safe = safe.copy()
        si = tuple(int(v) for v in self.floor.idx(np.asarray(start_xy, float)))
        safe[si] = True
        lab, _ = ndimage.label(safe, structure=np.ones((3, 3), bool))
        comp = lab == lab[si]
        ii, jj = np.nonzero(comp)
        if len(ii) == 0:
            return None
        C = np.asarray(self.floor.centre(ii, jj)).T
        d = np.linalg.norm(C - np.asarray(goal_xy, float)[None], axis=1)
        k = int(np.argmin(d))
        return C[k] if d[k] <= radius and d[k] > 0 else None

    def _split_and_order(self, stations, robots, top):
        """Give each robot its own half of the stops (less chance of meeting),
        visit the outside stops first and the ones under the object last, by
        nearest-next order."""
        queues = {r: [] for r in robots}
        if not stations:
            return queues
        S = np.array(stations)
        axis = 0 if np.ptp(S[:, 0]) >= np.ptp(S[:, 1]) else 1
        order = np.argsort(S[:, axis])
        halves = np.array_split(order, len(robots))
        docks = sorted(robots, key=lambda r: self.sensors[r]["nominal"][axis, 3])
        for r, h in zip(docks, halves):
            pos = self.robot_T[r][:2, 3]
            todo = [S[i] for i in h]
            outside = [s for s in todo if not search.is_under_object(self.model, s[:2], top)]
            under = [s for s in todo if search.is_under_object(self.model, s[:2], top)]
            for group in (outside, under):
                while group:
                    k = int(np.argmin([np.linalg.norm(s[:2] - pos) for s in group]))
                    pos = group[k][:2]
                    queues[r].append(group.pop(k))
        return queues

    def _battery_check(self, r, path, mobile):
        """If the next leg would leave less than 25 % battery, drive back to the
        dock, charge to full (MiR250 1:16 charge ratio), and carry on.
        Returns True if we went to charge (so the caller re-plans from the dock)."""
        full = self.cfg["platform_models"]["MiR250"]["battery"]["run_time_h"]
        p = self.cfg["platform_models"]["MiR250"]
        leg_h = (sum(np.linalg.norm(np.diff(np.array(path), axis=0), axis=1)) / p["cruise_speed_m_s"]
                 + self.scanner["resolution_settings"][self.mode["fine_setting"]]["scan_seconds"]) / 3600
        if self.api.battery_hours_left(r) - leg_h > 0.25 * full:
            return False
        dock = self.sensors[r]["nominal"]
        home = self._plan_path(r, dock[:2, 3], mobile)
        if home is None:
            self.events.append(dict(agent=r, note="battery low but no path to dock"))
            return False
        yaw = float(np.degrees(np.arctan2(dock[1, 0], dock[0, 0])))
        T0 = self.api.drive(r, [tuple(q) for q in home], yaw)
        self.robot_T[r] = T0
        secs = self.api.charge(r)
        self.events.append(dict(agent=r, charged_at_dock_s=round(secs)))
        return True
