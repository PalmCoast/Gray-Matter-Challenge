"""The planner's scan session.

The planner never calls the simulator directly. It only says "please scan from
here, with this detail" (next_request) and is handed back the points
(receive_scan). run_demo.py is the go-between. This keeps a clear line between
the simulator and the autonomy, which the challenge asks for.
"""
import os
import time
import numpy as np
import open3d as o3d

from planner.hangar_map import HangarMap
from planner.registration import to_world, align_to_hangar
from planner import planning


class ScanRequest:
    """What the planner asks the scanner to do. Angles are in the hangar frame."""

    def __init__(self, position, step_deg, az_range, el_range, label):
        self.position = np.asarray(position, float)
        self.step_deg = step_deg
        self.az_range = az_range
        self.el_range = el_range
        self.label = label


# Folder where each cleaned scan is saved as it arrives.
SCANS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "out", "scans")


def crop_and_thin(object_points, voxel_m=0.001, floor_margin_m=0.02):
    """Keep only object points, drop anything on the floor, thin to 1 mm.

    Why thin to 1 mm: the score asks whether the surface is covered within 3 mm.
    Points 1 mm apart are well under that 3 mm tolerance, so thinning to 1 mm
    barely changes the score but makes the files much smaller.
    """
    pts = object_points[object_points[:, 2] > floor_margin_m]      # crop the floor
    if len(pts) == 0:
        return pts
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    return np.asarray(pcd.voxel_down_sample(voxel_m).points)


class Planner:
    def __init__(self, cfg):
        self.cfg = cfg
        self.hangar = HangarMap(cfg)
        self.height = cfg["platform"]["scanner_height_m"]
        self.survey_queue = [np.array([x, y, self.height]) for x, y in planning.SURVEY_SPOTS]
        self.ring_queue = []
        self.survey_object_points = []
        self.object_box = None
        self.saved_scans = []          # file paths only; the points live on disk
        os.makedirs(SCANS_DIR, exist_ok=True)
        for old in os.listdir(SCANS_DIR):   # clear scans from an earlier run
            if old.endswith(".ply"):
                os.remove(os.path.join(SCANS_DIR, old))
        self.log = []
        self.done = False

    # ---- asking for scans -------------------------------------------------
    def next_request(self):
        sc = self.cfg["scanner"]
        if self.survey_queue:
            pos = self.survey_queue[0]
            return ScanRequest(pos, self.cfg["plan"]["survey_step_deg"], (0, 360),
                               (sc["elevation_min_deg"], sc["elevation_max_deg"]), "survey")
        if self.object_box is None:
            self._plan_ring()
        if self.ring_queue:
            pos = self.ring_queue[0]
            lo, hi = self.object_box
            az, el, far = planning.aim_window(pos, lo, hi)
            el = (max(el[0], sc["elevation_min_deg"]), min(el[1], sc["elevation_max_deg"]))
            # Practice angular step from config (coarse on purpose; see config notes).
            return ScanRequest(pos, self.cfg["plan"]["practice_fine_step_deg"], az, el, "fine")
        self.done = True
        return None

    def _plan_ring(self):
        pts = np.vstack(self.survey_object_points)
        self.object_box = planning.object_box_from_points(pts)
        lo, hi = self.object_box
        print("  planner: object found from survey, extent x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f m"
              % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
        self.ring_queue = planning.ring_stations(lo, hi, self.cfg)

    # ---- receiving scans --------------------------------------------------
    def receive_scan(self, request, points_local, believed_position, believed_yaw_deg):
        """points_local: the scan's hit points in the scanner's own frame."""
        t0 = time.time()
        # 1. Place the scan using the pose the robot believes it has.
        rough = to_world(points_local, believed_position, believed_yaw_deg)
        # 2. Correct it by lining the hangar parts up with the known empty hangar.
        T, fitness = align_to_hangar(rough, self.hangar)
        world = rough @ T[:3, :3].T + T[:3, 3]
        # 3. Where the scanner really was, according to that correction.
        sensor_pos = T[:3, :3] @ np.asarray(believed_position) + T[:3, 3]
        # 4. Object points = beams that came back early compared with the empty hangar.
        obj = planning.find_object_points(world, sensor_pos, self.hangar)

        if request.label == "survey":
            self.survey_queue.pop(0)
            self.survey_object_points.append(obj)
        else:
            self.ring_queue.pop(0)

        # Process THIS scan now, before the next one arrives:
        #  - crop away the hangar (done above) and the floor,
        #  - voxel-thin the object points to 1 mm,
        #  - save the cleaned scan to disk and forget the raw points.
        # Why: memory stays small (we never hold every raw scan at once), and if
        # the run crashes, the scans finished so far are already safe on disk.
        cleaned = crop_and_thin(obj, voxel_m=0.001)
        path = os.path.join(SCANS_DIR, "scan_%02d.ply" % (len(self.saved_scans) + 1))
        o3d.io.write_point_cloud(path, o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cleaned)),
                                 write_ascii=False)
        self.saved_scans.append(path)

        self.log.append(dict(label=request.label, points=len(points_local), object_points=len(obj),
                             icp_fitness=fitness, seconds=time.time() - t0))
        print("  %-6s scan: %9d points, %8d on object, %7d kept after crop+1mm thin, ICP fitness %.3f"
              % (request.label, len(points_local), len(obj), len(cleaned), fitness))
        del points_local, rough, world, obj, cleaned

    # ---- result -----------------------------------------------------------
    def merged_object_cloud(self):
        """Merge at the end by reading the cleaned scans back from disk one by one."""
        parts = [np.asarray(o3d.io.read_point_cloud(p).points) for p in self.saved_scans]
        merged = np.vstack(parts)
        # Thin the merged cloud to 1 mm again, because scans overlap.
        return crop_and_thin(merged, voxel_m=0.001)
