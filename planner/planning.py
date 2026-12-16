"""Decide WHERE to scan, using only what the scans have shown so far.

Step 1 (survey): a few quick coarse scans from fixed spots. Any beam that comes
        back clearly shorter than it would in the empty hangar hit something new.
        Those hits tell us where the object is and how big it is.
Step 2 (ring):  stand stations in a ring around that detected object and scan
        finely, aiming each scan at the object.
"""
import numpy as np

# Fixed survey spots: (x, y) on the floor, well away from the middle.
SURVEY_SPOTS = [(-12.0, -8.0), (12.0, -8.0), (12.0, 8.0), (-12.0, 8.0)]


def find_object_points(points_world, sensor_position, hangar_map, margin_m=0.15):
    """Keep points whose beam was cut short compared with the empty hangar."""
    measured = np.linalg.norm(points_world - sensor_position, axis=1)
    dirs = (points_world - sensor_position) / measured[:, None]
    expected = hangar_map.expected_range(sensor_position, dirs)
    shorter = measured < expected - margin_m
    return points_world[shorter]


def object_box_from_points(object_points):
    """Robust bounds of the detected object (ignore a few stray noise points)."""
    lo = np.percentile(object_points, 0.5, axis=0)
    hi = np.percentile(object_points, 99.5, axis=0)
    return lo, hi


def ring_stations(lo, hi, cfg):
    """Stations evenly spaced on an ellipse around the detected object."""
    p = cfg["plan"]
    centre = (lo[:2] + hi[:2]) / 2
    rx = (hi[0] - lo[0]) / 2 + p["ring_clearance_m"]
    ry = (hi[1] - lo[1]) / 2 + p["ring_clearance_m"]
    h = cfg["hangar"]
    stations = []
    for k in range(p["stations_on_ring"]):
        a = 2 * np.pi * k / p["stations_on_ring"]
        x = np.clip(centre[0] + rx * np.cos(a), -h["length_x"] / 2 + 1.0, h["length_x"] / 2 - 1.0)
        y = np.clip(centre[1] + ry * np.sin(a), -h["width_y"] / 2 + 1.0, h["width_y"] / 2 - 1.0)
        stations.append(np.array([x, y, cfg["platform"]["scanner_height_m"]]))
    return stations


def aim_window(station, lo, hi, margin_deg=3.0):
    """Azimuth and elevation ranges (degrees, hangar frame) that cover the object box."""
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (0.0, hi[2])])
    v = corners - station
    az = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
    el = np.degrees(np.arctan2(v[:, 2], np.linalg.norm(v[:, :2], axis=1)))

    # Azimuths can wrap around +/-180. Centre them on the middle of the box first.
    mid = np.degrees(np.arctan2(lo[1] + hi[1] - 2 * station[1], lo[0] + hi[0] - 2 * station[0]))
    az_rel = (az - mid + 180) % 360 - 180
    az_range = (mid + az_rel.min() - margin_deg, mid + az_rel.max() + margin_deg)
    el_range = (el.min() - margin_deg, el.max() + margin_deg)
    farthest = np.linalg.norm(v, axis=1).max()
    return az_range, el_range, farthest


def fine_step_deg(farthest_m, cfg):
    """Angular step that puts points about target_spacing_m apart at the far side."""
    spacing = cfg["plan"]["target_spacing_m"]
    step = np.degrees(spacing / farthest_m)
    return max(step, cfg["plan"]["min_spacing_deg"])
