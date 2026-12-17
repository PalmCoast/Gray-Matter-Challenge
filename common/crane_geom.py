"""Which triangles of the hangar STL are the overhead crane's bridge girder.

The hangar model has the crane bridge parked at x = -12 m (girder centre line),
19.4-23.4 m high, spanning the hangar in y. The real bridge travels along x on
its runways, so the simulator and the planner's map both move these triangles
with the crane instead of leaving a parked "phantom" girder in place.

Rule (from the STL, no object involved): all three corners within 2.6 m of the
parked girder line in x, at least 19.2 m high, inside the walls. The trolley and
hook are part of the same triangles and are moved with the bridge in x only
(their small y travel along the girder is not modelled).
"""
import numpy as np


def crane_face_mask(vertices, faces, park_x, half_width=2.6, z_min=19.2):
    T = np.asarray(vertices)[np.asarray(faces)]            # every corner must be in the girder box
    return ((np.abs(T[:, :, 0] - park_x) <= half_width) & (T[:, :, 2] >= z_min) & (T[:, :, 2] <= 26.0)
            & (np.abs(T[:, :, 1]) < 36.0)).all(axis=1)


def split(vertices, faces, park_x):
    """(static_vertices, static_faces, crane_vertices, crane_faces)."""
    V, F = np.asarray(vertices, float), np.asarray(faces, np.int64)
    m = crane_face_mask(V, F, park_x)
    def sub(Fs):
        used, inv = np.unique(Fs.ravel(), return_inverse=True)
        return V[used], inv.reshape(-1, 3)
    sv, sf = sub(F[~m])
    cv, cf = sub(F[m]) if m.any() else (np.zeros((0, 3)), np.zeros((0, 3), np.int64))
    return sv, sf, cv, cf


def park_x(cfg):
    c = cfg.get("crane_scanner")
    return float(c["units"][0]["park_xy"][0]) if c else -12.0


def x_at(history, t):
    """Bridge x at time t from [(t_start, t_end, x_from, x_to), ...] (sorted by time)."""
    x = history[0][2]
    for t0, t1, a, b in history:
        if t < t0:
            break
        if t >= t1:
            x = b
        else:
            f = (t - t0) / max(t1 - t0, 1e-9)
            x = a + f * (b - a)
            break
    return x
