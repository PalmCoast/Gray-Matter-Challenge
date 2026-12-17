"""ScanAPI - the ONLY doorway between the planner and the simulator.

Real hardware gives the autonomy software a few things: it can ask a scanner
to scan, ask a robot to drive somewhere, and read battery levels. It gets
back measurements and the robot's OWN (imperfect) idea of where it is. It
never gets the truth. This class plays the part of that hardware.

Everything named eval_... is for scoring and logging only. The planner must
not call those (tests/test_separation.py checks the planner's source code).
"""
import numpy as np
from common import crane_geom

from common.geometry import make_pose, rot_xyz, rot_z, apply
from sim.scanner import RTC360


class ScanAPI:
    def __init__(self, world, cfg, seed=0):
        self.world = world
        self.cfg = cfg
        self.rng = np.random.default_rng(seed + 1000)
        self.collisions = []            # Rule 17: every collision is recorded here
        self.checks = {"robot_vs_hangar": 0, "robot_vs_object": 0, "robot_vs_robot": 0,
                       "crane_vs_object": 0, "crane_vs_hangar": 0, "fixed_vs_object": 0, "girder_vs_object": 0}
        self.captures = {}              # capture id -> details (true pose kept here only)
        self.clock = {}                 # seconds used by each agent (scanner or robot)
        self.timeline = {}              # robot id -> list of (t0, t1, xy0, xy1) for robot-robot checks
        self.battery = {}               # robot id -> hours of run time left
        self.scanner_on_h = {}          # scanner id -> hours its battery has been used
        self.sensors = {}
        self.trace = []                 # what really happened (true positions), for the replay viewer only
        self._setup_sensors()

    # ------------------------------------------------------------------ setup
    def _setup_sensors(self):
        cfg = self.cfg
        lay = cfg["layouts"][cfg.get("active_layout", "full11")]
        f = cfg["fixed_scanners"]
        for u in [u for u in f["units"] if u["id"] in lay["fixed"]]:
            nominal = make_pose(np.eye(3), np.array(u["xyz"], float))
            err = f["install_error_sigma"]
            true = make_pose(rot_xyz(*self.rng.normal(0, err["angle_deg"], 3)),
                             np.array(u["xyz"], float) + self.rng.normal(0, err["xyz_m"], 3))
            self.sensors[u["id"]] = dict(kind="fixed", model=u["model"], mount=u["mount"],
                                         nominal=nominal, true=true, believed=nominal)
            self.clock[u["id"]] = 0.0
            self.scanner_on_h[u["id"]] = 0.0
            # Collision check: is the scanner body inside or touching the object?
            self.checks["fixed_vs_object"] += 1
            d = self.world.dist_to_object(true[:3, 3][None])[0]
            if d < cfg["scanner_models"][u["model"]]["body_radius_m"]:
                self._log_collision(u["id"], "object", true[:3, 3], 0.0, "fixed scanner overlaps the object")
        m = cfg["mobile_scanners"]
        for u in [u for u in m["units"] if u["id"] in lay["mobile"]]:
            x, y, yaw = u["dock_xy_yaw"]
            z = u["scanner_height_m"]
            believed = make_pose(rot_z(yaw), [x, y, z])
            true = self._arrival_pose(believed, u["platform"])
            self.sensors[u["id"]] = dict(kind="mobile", model=u["model"], mount=u["mount"],
                                         platform=u["platform"], nominal=believed, true=true,
                                         believed=believed, z=z)
            self.clock[u["id"]] = 0.0
            self.timeline[u["id"]] = [(0.0, 0.0, true[:2, 3].copy(), true[:2, 3].copy())]
            self.battery[u["id"]] = cfg["platform_models"][u["platform"]]["battery"]["run_time_h"]
            self.scanner_on_h[u["id"]] = 0.0
            self._check_robot_pose(u["id"], true, 0.0)
        c = cfg.get("crane_scanner")
        self.crane_rig = list(c["units"][0]["park_xy"]) if c else None   # [bridge x, trolley y]
        px = crane_geom.park_x(cfg)
        self.crane_history = [(0.0, 0.0, px, px)]     # (t_start, t_end, x_from, x_to) of the bridge
        for u in [u for u in (c["units"] if c else []) if u["id"] in lay.get("crane", [])]:
            x, y = self._crane_unit_xy(u["id"], *self.crane_rig)
            nominal = make_pose(np.eye(3), [x, y, u["z"]])
            self.sensors[u["id"]] = dict(kind="crane", model=u["model"], mount=u["mount"], nominal=nominal,
                                         true=self._crane_arrival(nominal), believed=nominal, z=u["z"])
            self.clock[u["id"]] = 0.0
            self.scanner_on_h[u["id"]] = 0.0
            self._check_crane_xy(u["id"], np.array([x, y], float), 0.0)

    def _arrival_pose(self, believed, platform):
        """Where the robot REALLY stops when it thinks it is at 'believed'."""
        p = self.cfg["platform_models"][platform]
        s = p["arrival_error_sigma"]
        tilt = p["floor_tilt_sigma_deg"]
        yaw_b = np.degrees(np.arctan2(believed[1, 0], believed[0, 0]))
        R = rot_xyz(self.rng.normal(0, tilt), self.rng.normal(0, tilt), yaw_b + self.rng.normal(0, s["yaw_deg"]))
        t = believed[:3, 3] + [self.rng.normal(0, s["x_m"]), self.rng.normal(0, s["y_m"]), 0.0]
        return make_pose(R, t)

    # -------------------------------------------------------------- planner API
    def list_sensors(self):
        """What the planner may know: ids, kinds, mounts and NOMINAL (installed or dock) poses."""
        return {k: dict(kind=v["kind"], model=v["model"], mount=v["mount"], nominal=v["nominal"].copy())
                for k, v in self.sensors.items()}

    def capture(self, sensor_id, setting, start_time=None):
        """Record one full scan at a resolution setting. Returns a capture id.

        The real scanner records the whole dome; we only work out the beams the
        planner later asks for (see rays()). Time is charged for the full scan.
        """
        s = self.sensors[sensor_id]
        model = self.cfg["scanner_models"][s["model"]]
        rs = model["resolution_settings"][setting]
        t0 = self.clock[sensor_id] if start_time is None else max(self.clock[sensor_id], start_time)
        secs = rs["scan_seconds"] + (model["hdr_imaging_seconds"] if model.get("hdr_imaging") else 0)
        self.clock[sensor_id] = t0 + secs
        self.scanner_on_h[sensor_id] += secs / 3600
        if s["kind"] == "mobile":
            self.battery[sensor_id] -= secs / 3600
        cid = len(self.captures)
        self.trace.append(dict(agent=sensor_id, kind="scan", setting=setting, t0=round(t0, 1),
                               t1=round(self.clock[sensor_id], 1), xyz=[round(float(v), 3) for v in s["true"][:3, 3]]))
        self.captures[cid] = dict(sensor=sensor_id, setting=setting, step=rs["step_deg"],
                                  crane_x=crane_geom.x_at(self.crane_history, t0),
                                  true=s["true"].copy(), t_start=t0, t_end=self.clock[sensor_id],
                                  scanner=RTC360(self.world, model, s["mount"], np.random.default_rng(self.rng.integers(1 << 31)),
                                                 max_range=rs.get("max_range_m")))
        return cid

    def rays(self, capture_id, step_deg, az_range, el_range):
        """Beams from a capture inside an angle window, as scanner-frame point chunks.

        step_deg may be coarser than the capture's setting (we read a subset of
        the recorded beams) but never finer - the scanner did not record that.
        """
        c = self.captures[capture_id]
        if step_deg < c["step"] * 0.999:
            raise ValueError("asked for finer beams than the scan recorded")
        self.world.set_crane_x(c["crane_x"])          # where the crane bridge was during this scan
        yield from c["scanner"].scan_window(c["true"], step_deg, az_range, el_range)

    def battery_hours_left(self, robot_id):
        return self.battery[robot_id]

    def drive(self, robot_id, waypoints_xy, final_yaw_deg, start_time=None):
        """Drive a robot along waypoints (hangar x, y in metres).

        Returns the pose the robot BELIEVES it reached (its odometry/localisation
        estimate). The true pose differs by the MiR250's positioning error.
        Collisions with the object, the hangar and the other robot are checked
        along the real path and logged.
        """
        s = self.sensors[robot_id]
        p = self.cfg["platform_models"][s["platform"]]
        t = self.clock[robot_id] if start_time is None else max(self.clock[robot_id], start_time)
        start_true = s["true"][:2, 3].copy()
        believed_goal = make_pose(rot_z(final_yaw_deg), [waypoints_xy[-1][0], waypoints_xy[-1][1], s["z"]])
        new_true = self._arrival_pose(believed_goal, s["platform"])
        # The real path follows the commanded one, shifted by the error that
        # grows from the start error to the arrival error.
        cmd = np.array([s["believed"][:2, 3]] + [np.array(w, float) for w in waypoints_xy])
        err0 = start_true - s["believed"][:2, 3]
        err1 = new_true[:2, 3] - cmd[-1]
        seg_len = np.linalg.norm(np.diff(cmd, axis=0), axis=1)
        total = max(seg_len.sum(), 1e-6)
        done = 0.0
        heading = np.degrees(np.arctan2(s["believed"][1, 0], s["believed"][0, 0]))
        for i, L in enumerate(seg_len):
            if L < 1e-6:
                continue
            a, b = cmd[i], cmd[i + 1]
            new_heading = np.degrees(np.arctan2(b[1] - a[1], b[0] - a[0]))
            turn = abs((new_heading - heading + 180) % 360 - 180)
            t += turn / p["turn_rate_deg_s"]
            heading = new_heading
            dt = self._trapezoid_time(L, p["cruise_speed_m_s"], p["acceleration_m_s2"])
            n = max(2, int(L / 0.25) + 1)
            for k in range(n):
                f = k / (n - 1)
                frac = (done + f * L) / total
                xy = a + f * (b - a) + err0 + frac * (err1 - err0)
                self._check_robot_xy(robot_id, xy, heading, t + f * dt)
            p0 = a + err0 + (done / total) * (err1 - err0)
            done += L
            p1 = b + err0 + (done / total) * (err1 - err0)
            self.timeline[robot_id].append((t, t + dt, p0, p1))
            t += dt
        final_turn = abs((final_yaw_deg - heading + 180) % 360 - 180)
        t += final_turn / p["turn_rate_deg_s"] + p["settle_s"]
        self.battery[robot_id] -= (t - self.clock[robot_id]) / 3600
        self.trace.append(dict(agent=robot_id, kind="drive", t0=round(self.clock[robot_id], 1), t1=round(t, 1),
                               path=[[round(float(a), 2), round(float(b), 2)] for a, b in
                                     [start_true] + [w + err0 + (err1 - err0) * (i + 1) / len(waypoints_xy)
                                                     for i, w in enumerate(np.array(waypoints_xy, float))]]))
        self.clock[robot_id] = t
        s["true"] = new_true
        s["believed"] = believed_goal
        self._check_robot_pose(robot_id, new_true, t)
        return believed_goal.copy()

    def set_localisation(self, robot_id, T_est):
        """The planner tells the robot its corrected pose (after registration)."""
        self.sensors[robot_id]["believed"] = T_est.copy()

    def charge(self, robot_id):
        """Robot sits on its dock charger until full (MiR250 charge ratio 1:16). Only works at the dock."""
        s = self.sensors[robot_id]
        if np.linalg.norm(s["true"][:2, 3] - s["nominal"][:2, 3]) > 1.0:
            raise ValueError(robot_id + " must be on its dock to charge")
        p = self.cfg["platform_models"][s["platform"]]["battery"]
        used = p["run_time_h"] - self.battery[robot_id]
        t0 = self.clock[robot_id]
        self.clock[robot_id] += used / p["charge_ratio"] * 3600
        self.battery[robot_id] = p["run_time_h"]
        self.trace.append(dict(agent=robot_id, kind="charge", t0=round(t0, 1), t1=round(self.clock[robot_id], 1),
                               xyz=[round(float(v), 3) for v in s["true"][:3, 3]]))
        return used / p["charge_ratio"] * 3600

    def _crane_unit(self, unit_id):
        return next(u for u in self.cfg["crane_scanner"]["units"] if u["id"] == unit_id)

    def _crane_unit_xy(self, unit_id, bx, ty):
        """Where a crane-carried scanner is for bridge position bx and trolley position ty.
        Trolley units (default) move in x and y; bridge units only in x."""
        u = self._crane_unit(unit_id)
        if u.get("carrier", "trolley") == "bridge":
            return bx + u.get("offset_x", 0.0), u["y"]
        return bx + u.get("offset_x", 0.0), ty + u.get("offset_y", 0.0)

    def move_crane(self, crane_id, x, y, start_time=None):
        """Move the crane so that scanner crane_id ends over floor point (x, y) (a bridge-
        mounted scanner can only change x). Bridge (x) and trolley (y) move at the same
        time, and EVERY scanner on the crane moves with it (one crane, one clock).
        Returns the pose the crane encoders report for crane_id."""
        c = self.cfg["crane_scanner"]
        on_crane = [k for k, v in self.sensors.items() if v["kind"] == "crane"]
        u = self._crane_unit(crane_id)
        bx0, ty0 = self.crane_rig
        bx = float(np.clip(x - u.get("offset_x", 0.0), *c["bridge_x_range_m"]))
        ty = ty0 if u.get("carrier", "trolley") == "bridge" else float(np.clip(y - u.get("offset_y", 0.0), *c["trolley_y_range_m"]))
        t = max(self.clock[k] for k in on_crane)
        if start_time is not None:
            t = max(t, start_time)
        dt = max(self._trapezoid_time(abs(bx - bx0), c["bridge_speed_m_s"], c["acceleration_m_s2"]),
                 self._trapezoid_time(abs(ty - ty0), c["trolley_speed_m_s"], c["acceleration_m_s2"]))
        n = max(2, int(np.hypot(bx - bx0, ty - ty0) / 0.25) + 1)
        t1 = t + dt + c["settle_s"]
        for k in on_crane:
            s = self.sensors[k]
            a = np.array(self._crane_unit_xy(k, bx0, ty0))
            b = np.array(self._crane_unit_xy(k, bx, ty))
            for i in range(n):
                f = i / (n - 1)
                self._check_crane_xy(k, a + f * (b - a), t + f * dt)
            believed = make_pose(np.eye(3), [b[0], b[1], s["z"]])
            s["true"] = self._crane_arrival(believed)
            s["believed"] = believed
            self.trace.append(dict(agent=k, kind="crane_move", t0=round(t, 1), t1=round(t1, 1),
                                   path=[[round(float(a[0]), 2), round(float(a[1]), 2)], [round(float(b[0]), 2), round(float(b[1]), 2)]]))
            self.clock[k] = t1
        # the bridge girder itself sweeps from bx0 to bx: check it against the object
        m = max(2, int(abs(bx - bx0) / 0.5) + 1)
        for i in range(m):
            f = i / (m - 1)
            self.checks["girder_vs_object"] = self.checks.get("girder_vs_object", 0) + 1
            gap = self.world.crane_girder_gap_to_object(bx0 + f * (bx - bx0))
            if gap < c["body_clearance_m"]:
                self._log_collision("CRANE_BRIDGE", "object", [bx0 + f * (bx - bx0), ty, 19.5], t + f * dt,
                                    "crane bridge girder touched the object (gap %.2f m)" % gap)
        self.crane_history.append((t, t + dt, bx0, bx))
        self.crane_rig = [bx, ty]
        return self.sensors[crane_id]["believed"].copy()

    def crane_pose_reported(self, crane_id):
        """Encoder-reported pose of any scanner on the crane (after a move)."""
        return self.sensors[crane_id]["believed"].copy()

    def _crane_arrival(self, believed):
        e = self.cfg["crane_scanner"]["position_error_sigma"]
        R = rot_xyz(*self.rng.normal(0, e["angle_deg"], 3))
        t = believed[:3, 3] + np.r_[self.rng.normal(0, e["xy_m"], 2), 0.0]
        return make_pose(R, t)

    def _check_crane_xy(self, crane_id, xy, t):
        c = self.cfg["crane_scanner"]
        p = np.array([[xy[0], xy[1], self.sensors[crane_id]["z"]]])
        self.checks["crane_vs_object"] += 1
        self.checks["crane_vs_hangar"] += 1
        if self.world.dist_to_object(p)[0] < c["body_clearance_m"]:
            self._log_collision(crane_id, "object", p[0], t, "crane scanner touched the object")
        if self.world.dist_to_static_hangar(p)[0] < 0.05:
            self._log_collision(crane_id, "hangar", p[0], t, "crane scanner touched the hangar")

    @staticmethod
    def _trapezoid_time(L, v, a):
        """Time to drive L metres: speed up at a, cruise at v, slow down at a."""
        if L <= v * v / a:
            return 2 * np.sqrt(L / a)
        return L / v + v / a

    # ------------------------------------------------------------ collisions
    def _robot_body_points(self, robot_id, xy, heading_deg):
        s = self.sensors[robot_id]
        fp = self.cfg["platform_models"][s["platform"]]["footprint_m"]
        L, Wd = fp["length"] / 2, fp["width"] / 2
        u = np.linspace(-1, 1, 7)
        outline = np.concatenate([np.stack([u * L, np.full(7, Wd)], 1), np.stack([u * L, np.full(7, -Wd)], 1),
                                  np.stack([np.full(7, L), u * Wd], 1), np.stack([np.full(7, -L), u * Wd], 1)])
        c, sn = np.cos(np.deg2rad(heading_deg)), np.sin(np.deg2rad(heading_deg))
        world = outline @ np.array([[c, sn], [-sn, c]]) + xy
        pts = [np.column_stack([world, np.full(len(world), z)]) for z in (0.05, fp["height"])]
        ang = np.linspace(0, 2 * np.pi, 12, endpoint=False)
        r = self.cfg["scanner_models"][s["model"]]["body_radius_m"]
        pts.append(np.column_stack([xy[0] + r * np.cos(ang), xy[1] + r * np.sin(ang), np.full(12, s["z"])]))
        return np.vstack(pts)

    def _check_robot_xy(self, robot_id, xy, heading, t):
        pts = self._robot_body_points(robot_id, np.asarray(xy, float), heading)
        self.checks["robot_vs_object"] += 1
        self.checks["robot_vs_hangar"] += 1
        self.checks["robot_vs_robot"] += len(self.timeline) - 1
        if self.world.dist_to_object(pts).min() < 0.02:
            self._log_collision(robot_id, "object", np.r_[xy, 0.0], t, "robot body touched the object")
        if self.world.dist_to_hangar(pts[pts[:, 2] > 0.04]).min() < 0.02:
            self._log_collision(robot_id, "hangar", np.r_[xy, 0.0], t, "robot body touched the hangar")
        for other, tl in self.timeline.items():
            if other == robot_id:
                continue
            q = self._position_at(tl, t)
            if np.linalg.norm(q - xy) < 0.98:     # two MiR250 footprints touch below ~0.98 m
                self._log_collision(robot_id, "robot:" + other, np.r_[xy, 0.0], t, "robots too close")

    def _check_robot_pose(self, robot_id, T, t):
        heading = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        self._check_robot_xy(robot_id, T[:2, 3], heading, t)

    @staticmethod
    def _position_at(tl, t):
        for t0, t1, p0, p1 in reversed(tl):
            if t0 <= t:
                if t >= t1 or t1 <= t0:
                    return p1
                return p0 + (t - t0) / (t1 - t0) * (p1 - p0)
        return tl[0][2]

    def _log_collision(self, who, what, where, t, note):
        # Only log a new event if this pair was not already colliding very near here.
        for c in self.collisions[-20:]:
            if c["who"] == who and c["with"] == what and np.linalg.norm(np.array(c["where"][:2]) - where[:2]) < 0.5:
                return
        self.collisions.append(dict(who=who, **{"with": what}, where=[round(float(v), 3) for v in where],
                                    time_s=round(float(t), 1), note=note))

    # ------------------------------------------------- EVALUATION ONLY below
    def eval_true_pose(self, capture_id):
        """EVAL ONLY: the true pose of a capture, for the pose-error report."""
        return self.captures[capture_id]["true"].copy()

    def eval_true_object(self):
        """EVAL ONLY: the true object mesh (trimesh) for coverage scoring."""
        return self.world.object
