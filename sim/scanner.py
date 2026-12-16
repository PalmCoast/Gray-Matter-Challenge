"""Virtual laser scanner: fires a grid of rays from a sensor pose and returns the hits.

SIMULATOR ONLY. Like a real terrestrial scanner (e.g. Leica RTC360), it spins
around and measures the distance to whatever each laser beam hits first.
"""
import numpy as np
import open3d as o3d


def scan_directions(step_deg, az_range, el_range):
    """Unit vectors for every beam of a scan, in the scanner's own frame.

    step_deg  : angle between neighbouring beams (smaller = denser points)
    az_range  : (start, stop) degrees around the scanner, 0 = scanner's +X
    el_range  : (low, high) degrees up/down, 0 = level, 90 = straight up
    """
    az = np.deg2rad(np.arange(az_range[0], az_range[1], step_deg))
    el = np.deg2rad(np.arange(el_range[0], el_range[1] + 1e-9, step_deg))
    A, E = np.meshgrid(az, el)
    dirs = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], axis=-1)
    return dirs.reshape(-1, 3)


class VirtualScanner:
    def __init__(self, simulator, cfg, seed=0):
        self.sim = simulator
        self.cfg = cfg["scanner"]
        self.rng = np.random.default_rng(seed)

    def scan(self, true_position, true_yaw_deg, step_deg, az_range, el_range=None):
        """Scan from the TRUE pose and return hit points in the SCANNER'S OWN frame.

        A real scanner does not know where it is in the hangar; it only reports
        points relative to itself. So we do the same here.
        """
        if el_range is None:
            el_range = (self.cfg["elevation_min_deg"], self.cfg["elevation_max_deg"])
        dirs_local = scan_directions(step_deg, az_range, el_range)

        # Turn the local beam directions into hangar directions using the true yaw.
        yaw = np.deg2rad(true_yaw_deg)
        R = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                      [np.sin(yaw), np.cos(yaw), 0],
                      [0, 0, 1]])
        dirs_world = dirs_local @ R.T

        origin = np.asarray(true_position, float)
        # Cast in chunks to keep memory modest.
        kept_t, kept_dirs = [], []
        chunk = 4_000_000
        for i in range(0, len(dirs_world), chunk):
            d_world = dirs_world[i:i + chunk]
            rays = np.hstack([np.tile(origin, (len(d_world), 1)), d_world]).astype(np.float32)
            t = self.sim.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            # Keep only beams that hit something within the scanner's working range.
            ok = np.isfinite(t) & (t >= self.cfg["min_range_m"]) & (t <= self.cfg["max_range_m"])
            kept_t.append(t[ok])
            kept_dirs.append(dirs_local[i:i + chunk][ok])
        t = np.concatenate(kept_t)
        dirs_local = np.concatenate(kept_dirs)

        # Range noise: the measured distance is a little long or short.
        noise = self.rng.normal(0.0, self.cfg["range_noise_mm"] / 1000.0, size=len(t))
        points_local = dirs_local * (t + noise)[:, None]
        return points_local
