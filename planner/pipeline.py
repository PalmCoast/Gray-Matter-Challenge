"""The autonomy, start to finish.

Inputs : the hangar STL path, our config, and a ScanAPI (the hardware).
Output : one stitched PLY of the object in the hangar frame.

Order of work
  1. SURVEY  - every fixed scanner (catwalks + crane hook) takes a quick
               low-resolution full-dome scan at the same time. Returns that are
               not hangar and not our spheres are the object. This finds the
               object anywhere on the 80 x 72 m floor without driving anywhere.
  2. SIZE UP - build a light sketch of the object, measure its size.
  3. FIXED FINE SCANS - every fixed scanner re-scans at high resolution,
               aimed at the object, and solves its pose from the spheres.
  4. ROBOTS  - pick robot stops suited to the object's size (greedy next best
               view), split them between the two robots, and drive them in
               parallel. A robot only drives through floor a laser has seen to
               be clear. Each stop: high-res scan, pose from spheres, keep the
               object points.
  5. MERGE   - tiles are merged and written to one PLY.
"""
import os
import time
import numpy as np

from common.geometry import apply, inverse, to_az_el, angle_window
from planner.hangar_map import HangarMap
from planner.registration import register_capture
from planner.cloud_store import TiledCloudStore
from planner.occupancy import FloorMap
from planner import search


class Planner:
    def __init__(self, hangar_stl, cfg, mode, api, work_dir, log=print):
        self.cfg = cfg
        self.mode = cfg["modes"][mode]
        self.api = api
        self.log = log
        self.hmap = HangarMap(hangar_stl, cfg)
        self.store = TiledCloudStore(work_dir)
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

    # ------------------------------------------------------------ helpers
    def _el_limits(self, sensor_id):
        m = self.sensors[sensor_id]["mount"]
        return tuple(self.scanner["elevation_upright_deg" if m == "upright" else "elevation_inverted_deg"])

    def _step(self, setting):
        return self.scanner["resolution_settings"][setting]["step_deg"]

    def _register(self, sensor_id, cid, T0, setting, use_spheres=True):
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

    def _object_points(self, cid, sensor_id, T, window, step, keep_range):
        """Read the beams in a window, keep the object returns, file them on disk.

        A return is called "object" if it is more than 3 cm from every hangar
        surface, is not on one of our spheres, and is within the trusted range.
        """
        kept = 0
        idx = self.sensor_names.index(sensor_id)
        for chunk in self.api.rays(cid, step, window[0], window[1]):
            rng = np.linalg.norm(chunk, axis=1)
            chunk = chunk[rng < keep_range]
            if len(chunk) == 0:
                continue
            w = apply(T, chunk.astype(np.float64))
            d = self.hmap.distance(w)
            obj = w[d > self.cfg["planning"]["object_gap_m"]]
            obj = obj[~self.hmap.near_sphere(obj)]
            self.store.add(obj.astype(np.float32), idx)
            self.floor.add_object(obj[::50])
            kept += len(obj)
        return kept

    def _aim(self, T, pts_world, el_limits, setting):
        """Angle window covering the given object points, and the beam step to use.

        The step is the scanner's real step for the setting, made coarser only
        if the window would need more beams than this mode's computer budget.
        """
        local = apply(inverse(T), pts_world)
        az, el, _ = to_az_el(local)
        (a0, a1), (e0, e1) = angle_window(az, el, margin_deg=1.0)
        e0, e1 = max(e0, el_limits[0]), min(e1, el_limits[1])
        area = max(a1 - a0, 0.1) * max(e1 - e0, 0.1)
        step = max(self._step(setting), np.sqrt(area / self.mode["max_object_rays_per_capture"]))
        return ((a0, a1), (e0, e1)), float(step)

    # ------------------------------------------------------------ main run
    def run(self):
        t_wall = time.time()
        fixed = [k for k, v in self.sensors.items() if v["kind"] == "fixed"]
        mobile = [k for k, v in self.sensors.items() if v["kind"] == "mobile"]
        survey, fine = self.mode["survey_setting"], self.mode["fine_setting"]

        # 1. SURVEY with every fixed scanner at once -----------------------
        self.log("1/5 survey: %d fixed scanners take a low-resolution dome scan" % len(fixed))
        found = []
        poses = {}
        for sid in fixed:
            cid = self.api.capture(sid, survey, start_time=0.0)
            T, info = self._register(sid, cid, self.sensors[sid]["nominal"], survey, use_spheres=False)
            poses[sid] = T
            el = self._el_limits(sid)
            read_step = max(self._step(survey), self.mode.get("survey_read_step_deg", 0.0))
            for chunk in self.api.rays(cid, read_step, (-180, 180), el):
                w = apply(T, chunk.astype(np.float64))
                d = self.hmap.distance(w)
                cand = w[d > 0.10]
                found.append(cand[~self.hmap.near_sphere(cand, 0.15)])
                self.floor.add_floor(w[(np.abs(w[:, 2]) < 0.05) & (d < 0.03)])
        found = np.vstack(found) if found else np.zeros((0, 3))
        self.model = search.object_model(found)
        if self.model is None:
            raise RuntimeError("survey found no object")
        lo, hi = search.extent(self.model)
        self.floor.add_object(np.asarray(self.model.points))
        self.log("2/5 object found: x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f m (%d sketch points)"
                 % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], len(self.model.points)))
        t_survey_done = max(self.api.clock[s] for s in fixed)

        # 3. FIXED FINE SCANS ---------------------------------------------
        self.log("3/5 fixed scanners: high-resolution scans aimed at the object")
        model_pts = np.asarray(self.model.points)
        for sid in fixed:
            cid = self.api.capture(sid, fine, start_time=t_survey_done)
            T, info = self._register(sid, cid, poses[sid], fine)
            near = model_pts[np.linalg.norm(model_pts - T[:3, 3], axis=1) < self.cfg["planning"]["keep_range_m"]["fixed"]]
            if len(near) == 0:
                continue
            window, step = self._aim(T, near, self._el_limits(sid), fine)
            n = self._object_points(cid, sid, T, window, step, self.cfg["planning"]["keep_range_m"]["fixed"])
            self.log("   %-7s pose by %-28s object points %9d (beam step %.4f deg)" % (sid, info["method"], n, step))

        # 4. ROBOTS ---------------------------------------------------------
        self.log("4/5 robots: choosing stops")
        mcfg = self.cfg["mobile_scanners"]
        top = mcfg["robot_top_m"]
        z = mcfg["units"][0]["scanner_height_m"]
        C, size_info = search.candidate_stations(self.model, self.floor, self.cfg, top)
        stations = search.choose_stations(self.model, C, z, self.cfg["planning"]["amr_view_range_m"],
                                          self.mode["max_amr_stations"])
        self.log("   object size %.1f m -> spacing %.1f m, %d candidate stops, %d chosen"
                 % (size_info["object_size_m"], size_info["spacing_m"], len(C), len(stations)))
        queues = self._split_and_order(stations, mobile, top)
        robot_T = {r: self.sensors[r]["nominal"] for r in mobile}
        for r in mobile:
            self.floor.mark_free_disc(robot_T[r][:2, 3], 1.5)
            self.api.clock[r] = max(self.api.clock[r], t_survey_done)
        deferred = {r: 0 for r in mobile}
        while any(queues.values()):
            r = min((m for m in mobile if queues[m]), key=lambda m: self.api.clock[m])
            goal = queues[r][0]
            others = [(robot_T[o][:2, 3], 1.6) for o in mobile if o != r]
            safe = self.floor.safe_mask(top, self.cfg["planning"]["robot_clearance_m"], others)
            path = self.floor.path(safe, robot_T[r][:2, 3], goal[:2])
            if path is None:
                queues[r].pop(0)
                if deferred[r] < 2 * len(stations) + 2 and len(queues[r]) > 0:
                    queues[r].append(goal)            # try again later, once more floor has been seen
                    deferred[r] += 1
                else:
                    self.events.append(dict(robot=r, skipped_stop=[round(float(v), 2) for v in goal[:2]]))
                continue
            queues[r].pop(0)
            self._battery_check(r, path)
            yaw = float(np.degrees(np.arctan2(goal[1] - path[-2][1], goal[0] - path[-2][0]))) if len(path) > 1 else 0.0
            T0 = self.api.drive(r, [tuple(p) for p in path], yaw)
            cid = self.api.capture(r, fine)
            T, info = self._register(r, cid, T0, fine)
            self.api.set_localisation(r, T)
            robot_T[r] = T
            self.floor.mark_free_disc(T[:2, 3], 1.0)
            near = model_pts[np.linalg.norm(model_pts - T[:3, 3], axis=1) < self.cfg["planning"]["keep_range_m"]["mobile"]]
            if len(near):
                window, step = self._aim(T, near, self._el_limits(r), fine)
                n = self._object_points(cid, r, T, window, step, self.cfg["planning"]["keep_range_m"]["mobile"])
            else:
                n = 0
            self.log("   %-6s stop (%6.1f,%6.1f) pose by %-18s spheres %3d  object pts %9d  t=%6.0fs"
                     % (r, T[0, 3], T[1, 3], info["method"], info["spheres_used"], n, self.api.clock[r]))

        # 5. MERGE -----------------------------------------------------------
        self.log("5/5 merging tiles")
        merged = self.store.merge(self.mode["merge_voxel_m"])
        return dict(merged_files=merged, raw_points=self.store.raw_points,
                    sim_time_s=max(self.api.clock.values()), wall_s=time.time() - t_wall,
                    size_info=size_info, stations=len(stations), events=self.events)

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
            pos = self.sensors[r]["nominal"][:2, 3]
            todo = [S[i] for i in h]
            outside = [s for s in todo if not search.is_under_object(self.model, s[:2], top)]
            under = [s for s in todo if search.is_under_object(self.model, s[:2], top)]
            for group in (outside, under):
                while group:
                    k = int(np.argmin([np.linalg.norm(s[:2] - pos) for s in group]))
                    pos = group[k][:2]
                    queues[r].append(group.pop(k))
        return queues

    def _battery_check(self, r, path):
        """Go and charge if the battery would get low (keep 20 % in reserve)."""
        full = self.cfg["platform_models"]["MiR250"]["battery"]["run_time_h"]
        if self.api.battery_hours_left(r) < 0.2 * full:
            secs = self.api.charge(r)
            self.events.append(dict(robot=r, charged_s=round(secs)))
