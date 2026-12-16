"""Small geometry helpers: poses as 4x4 matrices, angles, and the Kabsch fit.

A "pose" here is a 4x4 matrix T that takes a point from the scanner's own
frame into the hangar (world) frame:  p_world = R @ p_scanner + t
"""
import numpy as np


def rot_z(deg):
    a = np.deg2rad(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])


def rot_xyz(rx_deg, ry_deg, rz_deg):
    """Rotation from small roll (x), pitch (y) and yaw (z) angles in degrees."""
    rx, ry = np.deg2rad(rx_deg), np.deg2rad(ry_deg)
    Rx = np.array([[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]])
    return rot_z(rz_deg) @ Ry @ Rx


def make_pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def apply(T, pts):
    """Move an (N,3) array of points by pose T."""
    return pts @ T[:3, :3].T + T[:3, 3]


def inverse(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_pose(R.T, -R.T @ t)


def pose_error(T_est, T_true):
    """How far apart two poses are: (translation in mm, rotation in degrees)."""
    D = inverse(T_true) @ T_est
    ang = np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]) * 1000), float(ang)


def kabsch(src, dst):
    """Best rigid motion T with T(src) ~= dst (least squares, no scaling).

    src, dst: (N,3) matching points. Used to solve a scanner pose from the
    sphere centres it measured (src, scanner frame) and their surveyed
    positions (dst, hangar frame).
    """
    cs, cd = src.mean(0), dst.mean(0)
    H = (src - cs).T @ (dst - cd)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return make_pose(R, cd - R @ cs)


def directions(az_deg, el_deg):
    """Unit beam directions from azimuth (around) and elevation (up) angles."""
    az, el = np.deg2rad(az_deg), np.deg2rad(el_deg)
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)


def to_az_el(vec):
    """Inverse of directions(): (N,3) vectors -> azimuth, elevation (degrees), length."""
    r = np.linalg.norm(vec, axis=1)
    az = np.degrees(np.arctan2(vec[:, 1], vec[:, 0]))
    el = np.degrees(np.arcsin(np.clip(vec[:, 2] / np.maximum(r, 1e-9), -1, 1)))
    return az, el, r


def angle_window(az, el, margin_deg=0.5):
    """Smallest azimuth/elevation box (degrees) that holds all given angles.

    Azimuth wraps around at +/-180, so we look for the biggest empty gap in the
    circle and put the window on the other side of it.
    """
    a = np.sort(np.mod(az, 360.0))
    gaps = np.diff(np.concatenate([a, [a[0] + 360.0]]))
    k = int(np.argmax(gaps))
    if gaps[k] < 2 * margin_deg + 1.0:          # angles all the way round
        az_lo, az_hi = -180.0, 180.0
    else:
        az_lo = a[(k + 1) % len(a)]
        az_hi = a[k] + (360.0 if k + 1 < len(a) else 0.0)
        if az_hi < az_lo:
            az_hi += 360.0
        az_lo, az_hi = az_lo - margin_deg, az_hi + margin_deg
    return (az_lo, az_hi), (float(el.min()) - margin_deg, float(el.max()) + margin_deg)
