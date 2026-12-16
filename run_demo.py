"""One command for the whole practice pipeline:

    python run_demo.py

  planner asks for a scan  ->  simulator scans from there  ->  planner receives it
  ... repeat until the planner is done ...
  -> merge, thin out, write out/scan.ply -> score (eval only) -> demo/index.html
"""
import os
import time
import numpy as np
import yaml
import open3d as o3d
import plotly.graph_objects as go

from sim.scene import Simulator
from sim.scanner import VirtualScanner, scan_directions
from planner.pipeline import Planner
from eval.score import score_coverage

ROOT = os.path.dirname(os.path.abspath(__file__))


def yaw_error_pose(commanded, platform, rng):
    """The robot stops NEAR the commanded spot, not exactly on it (odometry error)."""
    shift = rng.normal(0, platform["odometry_error_m"] / 2, size=2)
    true_pos = commanded + np.array([shift[0], shift[1], 0.0])
    true_yaw = rng.normal(0, platform["odometry_error_deg"] / 2)
    return true_pos, true_yaw


def scan_in_world_window(scanner, true_pos, true_yaw, request):
    """Ask the virtual scanner for the beams inside the requested window.

    The planner gives the window in hangar angles. The scanner measures in its
    own frame, so we shift the azimuth window by the scanner's true yaw.
    Returns the hit points (scanner frame) and the beam count.
    """
    az_local = (request.az_range[0] - true_yaw, request.az_range[1] - true_yaw)
    points_local = scanner.scan(true_pos, true_yaw, request.step_deg, az_local, request.el_range)
    n_beams = len(scan_directions(request.step_deg, az_local, request.el_range))
    return points_local, n_beams


def write_viewer(cloud, path, max_points=40_000):
    """Static Plotly page of a thinned cloud. Open demo/index.html in a browser."""
    pts = cloud
    if len(pts) > max_points:
        pts = pts[np.random.default_rng(0).choice(len(pts), max_points, replace=False)]
    fig = go.Figure(go.Scatter3d(
        x=pts[:, 0], y=pts[:, 1], z=pts[:, 2], mode="markers",
        marker=dict(size=1.3, color=pts[:, 2], colorscale="Viridis", opacity=0.85)))
    fig.update_layout(title="Practice merged scan (object points only, thinned)",
                      scene=dict(aspectmode="data", xaxis_title="x (m)", yaxis_title="y (m)",
                                 zaxis_title="z (m)"),
                      margin=dict(l=0, r=0, t=40, b=0))
    fig.write_html(path, include_plotlyjs=True, full_html=True)


def main():
    t_start = time.time()
    with open(os.path.join(ROOT, "config", "sensors.yaml"), encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    sim = Simulator(cfg)                       # simulator side: knows the true aircraft
    scanner = VirtualScanner(sim, cfg)
    planner = Planner(cfg)                     # autonomy side: only sees scans
    rng = np.random.default_rng(42)

    platform = cfg["platform"]
    sim_seconds = 0.0
    last_pos = None
    scans = 0
    print("Running practice scan session...")
    while True:
        request = planner.next_request()
        if request is None:
            break
        scans += 1
        if scans > cfg["plan"]["max_sensors"] * 3:
            raise RuntimeError("too many scans - planner did not finish")

        # --- go-between: move the robot, scan, hand the points to the planner ---
        if last_pos is not None:
            sim_seconds += np.linalg.norm(request.position - last_pos) / platform["drive_speed_m_s"]
        last_pos = request.position
        true_pos, true_yaw = yaw_error_pose(request.position, platform, rng)
        points_local, n_beams = scan_in_world_window(scanner, true_pos, true_yaw, request)
        sim_seconds += n_beams / cfg["scanner"]["points_per_second"] + cfg["scanner"]["setup_seconds_per_scan"]

        # The robot reports the COMMANDED pose as its belief; ICP fixes the rest.
        planner.receive_scan(request, points_local, request.position, 0.0)

    # Merge: read the cleaned per-scan files (out/scans/scan_XX.ply) back from disk.
    merged = planner.merged_object_cloud()
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(merged))
    os.makedirs(os.path.join(ROOT, "out"), exist_ok=True)
    ply_path = os.path.join(ROOT, "out", "scan.ply")
    o3d.io.write_point_cloud(ply_path, pcd, write_ascii=False)

    # Score (EVALUATION ONLY).
    scores = score_coverage(sim.aircraft, np.asarray(pcd.points))

    os.makedirs(os.path.join(ROOT, "demo"), exist_ok=True)
    write_viewer(np.asarray(pcd.points), os.path.join(ROOT, "demo", "index.html"))

    print()
    print("================ RESULTS (practice toy scene) ================")
    print("scans taken            : %d" % scans)
    print("merged points in PLY   : %d" % len(pcd.points))
    print("coverage within   3 mm : %6.2f %%   <- the 30%% challenge score" % scores["coverage_3mm_pct"])
    print("coverage within  10 mm : %6.2f %%" % scores["coverage_10mm_pct"])
    print("coverage within 100 mm : %6.2f %%" % scores["coverage_100mm_pct"])
    print("RMS distance to surface: %6.2f mm" % scores["rms_mm"])
    print("stray points > 100 mm  : %d" % scores["stray_points_over_100mm"])
    print("simulated scan time    : %6.1f min  (drive + scan + setup, from config assumptions)" % (sim_seconds / 60))
    print("computer run time      : %6.1f s" % (time.time() - t_start))
    print("wrote out/scan.ply, out/scans/scan_XX.ply and demo/index.html")


if __name__ == "__main__":
    main()
