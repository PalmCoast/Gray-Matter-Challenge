"""Work out WHERE a scanner was when it scanned (its pose), from its own data.

Rule 8 forbids using the simulator's true poses. We get a pose in two steps:

 Step 1 - coarse: start from the robot's own guess (MiR250 says it is within
          about +/-6-9 cm and +/-4 deg) or the bracket's surveyed pose, then
          line up a sparse set of beams with the hangar map using ICP. That
          gets us to about a centimetre.
 Step 2 - fine: predict where each reference sphere should appear, read the
          dense beams around it, fit the sphere centre, then solve the pose
          that best maps the measured centres onto their surveyed positions
          (Kabsch). Many spheres spread around the hangar give millimetre poses.
          The coverage score needs points within 3 mm, so this step matters most.
"""
import numpy as np
import open3d as o3d

from common.geometry import apply, inverse, kabsch, to_az_el


def icp_to_hangar(points_local, T0, hmap):
    """Coarse-to-fine point-to-plane ICP against the hangar cloud."""
    src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points_local.astype(np.float64)))
    T = T0.copy()
    fitness = 0.0
    for voxel, max_corr in ((0.5, 1.5), (0.25, 0.4), (0.12, 0.12)):
        s = src.voxel_down_sample(voxel)
        res = o3d.pipelines.registration.registration_icp(
            s, hmap.reference, max_corr, T,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=40))
        T, fitness = res.transformation, res.fitness
    return T, fitness


def fit_sphere_centre(pts, c0, radius, iters=10):
    """Least-squares centre of a sphere of known radius through the points."""
    c = c0.copy()
    for _ in range(iters):
        v = pts - c
        d = np.linalg.norm(v, axis=1)
        r = d - radius                       # how far each point is off the sphere
        J = -v / d[:, None]                  # how r changes when the centre moves
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        c = c + step
        if np.linalg.norm(step) < 1e-6:
            break
    rms = float(np.sqrt(np.mean((np.linalg.norm(pts - c, axis=1) - radius) ** 2)))
    return c, rms


def _measure_spheres(api, cid, Tg, hmap, el_limits, capture_step, max_sphere_range, slack=0.0):
    """Look for our reference spheres where pose guess Tg says they should be."""
    pos = Tg[:3, 3]
    hit, dist = hmap.first_hit(pos, hmap.spheres)
    visible = (dist > 1.5) & (dist < max_sphere_range) & ((~np.isfinite(hit)) | (hit > dist - hmap.sphere_r * 1.5))
    local_c = apply(inverse(Tg), hmap.spheres[visible])
    az, el, d = to_az_el(local_c)
    ok = (el > el_limits[0] + 1) & (el < el_limits[1] - 1)
    world_c = hmap.spheres[visible][ok]
    local_c, az, el, d = local_c[ok], az[ok], el[ok], d[ok]

    step = capture_step  # the finest beams this capture recorded
    measured, surveyed, fits = [], [], []
    R = hmap.sphere_r
    for k in range(len(world_c)):
        half = np.degrees(np.arctan2(R * 1.5 + 0.03 + slack, d[k]))
        if (2 * half / step) < 8:            # too far: too few beams on the sphere
            continue
        chunks = list(api.rays(cid, step, (az[k] - half, az[k] + half), (el[k] - half, el[k] + half)))
        if not chunks:
            continue
        p = np.vstack(chunks).astype(np.float64)
        dd = np.linalg.norm(p - local_c[k], axis=1)
        p = p[dd < R + 0.04 + slack]
        if len(p) < 25:
            continue
        c, rms = fit_sphere_centre(p, local_c[k], R)
        if rms > 0.004 or np.linalg.norm(c - local_c[k]) > 0.05 + slack:
            continue                          # partly hidden or a bad fit: skip it
        measured.append(c)
        surveyed.append(world_c[k])
        fits.append(rms)
    return measured, surveyed



def register_capture(api, cid, T0, hmap, el_limits, reg_step, capture_step, use_spheres=True, max_sphere_range=40.0):
    """Return (estimated pose, info dict, sparse world points for mapping)."""
    sparse = np.vstack(list(api.rays(cid, reg_step, (-180, 180), el_limits)) or [np.zeros((0, 3), np.float32)])
    T1, fit = icp_to_hangar(sparse, T0, hmap)
    info = dict(icp_fitness=round(float(fit), 3), spheres_used=0, method="hangar ICP")
    if not use_spheres:
        return T1, info, apply(T1, sparse)

    # ---- predict which spheres the scanner should see, and fit them ------
    # First from the ICP pose; if that finds too few (ICP can slide when the
    # object hides much of the hangar), try again from the odometry guess.
    measured, surveyed = _measure_spheres(api, cid, T1, hmap, el_limits, capture_step, max_sphere_range)
    if len(measured) < 4 and np.linalg.norm(T1[:3, 3] - T0[:3, 3]) > 0.02:
        # ICP usually gets the heading right even when it slides sideways, and
        # odometry gets the position right to a few cm: combine the two, and
        # search a little wider around each predicted sphere.
        Th = T1.copy()
        Th[:3, 3] = T0[:3, 3]
        for Tg in (Th, T0):
            m2, s2 = _measure_spheres(api, cid, Tg, hmap, el_limits, capture_step, max_sphere_range, slack=0.08)
            if len(m2) > len(measured):
                measured, surveyed = m2, s2
                info["icp_slid_m"] = round(float(np.linalg.norm(T1[:3, 3] - T0[:3, 3])), 3)
            if len(measured) >= 4:
                break
    if len(measured) < 4:
        info["method"] = "hangar ICP (too few spheres)"
        return T1, info, apply(T1, sparse)

    # ---- solve the pose from sphere centres, dropping bad matches -------
    src, dst = np.array(measured), np.array(surveyed)
    keep = np.ones(len(src), bool)
    for _ in range(5):
        T = kabsch(src[keep], dst[keep])
        res = np.linalg.norm(apply(T, src) - dst, axis=1)
        new_keep = res < max(0.003, 3 * np.median(res[keep]))
        if new_keep.sum() < 4 or (new_keep == keep).all():
            break
        keep = new_keep
    T = kabsch(src[keep], dst[keep])
    res = np.linalg.norm(apply(T, src[keep]) - dst[keep], axis=1)
    info.update(method="sphere resection", spheres_used=int(keep.sum()),
                sphere_residual_mm=round(float(np.sqrt(np.mean(res ** 2)) * 1000), 2))
    return T, info, apply(T, sparse)
