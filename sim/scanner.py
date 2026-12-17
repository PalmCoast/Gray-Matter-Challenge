"""Virtual Leica RTC360.

SIMULATOR ONLY. Given the scanner's TRUE pose, it fires laser beams on an
angle grid and returns what a real scanner reports: points in the scanner's
own frame, with realistic noise. It never tells anyone its true pose.

Noise model (from the RTC360 datasheet accuracy figures, derated):
  * range error  sigma = (1.0 mm + 10 ppm x range) x derate
  * angle error  sigma = 18 arc-seconds x derate, on both angles
These are the accuracy numbers, not the smaller "range noise" numbers, so the
model is deliberately not best case (the brief asks for realistic tolerances).
"""
import numpy as np

from common.geometry import directions, apply


class RTC360:
    """One scanner. 'inverted' means hung upside down: same maths, but the
    60 degree blind cone points up at the hook instead of down at the floor."""

    def __init__(self, world, model_cfg, mount, rng, max_range=None):
        self.world = world
        self.m = model_cfg
        self.mount = mount
        self.rng = rng
        el = model_cfg["elevation_upright_deg"] if mount == "upright" else model_cfg["elevation_inverted_deg"]
        self.el_limits = el
        self.max_range = min(model_cfg["range_m"][1], max_range or 1e9)   # e.g. 65 m at the 3 mm setting
        acc = model_cfg["accuracy"]
        k = model_cfg["noise_derate_factor"]
        self.sig_r0 = acc["range_accuracy_mm"] / 1000 * k
        self.sig_rppm = acc["range_accuracy_ppm"] * 1e-6 * k
        self.sig_ang = np.deg2rad(acc["angular_accuracy_arcsec"] / 3600) * k

    def scan_window(self, T_true, step_deg, az_range, el_range, max_chunk=3_000_000):
        """Yield point chunks (scanner frame, float32) for one angle window."""
        el_lo = max(el_range[0], self.el_limits[0])
        el_hi = min(el_range[1], self.el_limits[1])
        if el_hi <= el_lo:
            return
        az = np.arange(az_range[0], az_range[1], step_deg)
        el = np.arange(el_lo, el_hi + 1e-9, step_deg)
        if len(az) == 0 or len(el) == 0:
            return
        rows_per_chunk = max(1, max_chunk // len(el))
        R, t = T_true[:3, :3], T_true[:3, 3]
        rmin, rmax = self.m["range_m"][0], self.max_range
        for i in range(0, len(az), rows_per_chunk):
            A, E = np.meshgrid(az[i:i + rows_per_chunk], el, indexing="ij")
            d_local = directions(A.ravel(), E.ravel())
            d_world = d_local @ R.T
            rays = np.hstack([np.broadcast_to(t, d_world.shape), d_world])
            rng_true = self.world.cast(rays)
            ok = np.isfinite(rng_true) & (rng_true >= rmin) & (rng_true <= rmax)
            if not ok.any():
                continue
            r = rng_true[ok]
            n = len(r)
            # Noisy measurement: perturb range and both angles.
            r = r + self.rng.normal(0, 1, n) * (self.sig_r0 + self.sig_rppm * r)
            a_noisy = np.deg2rad(A.ravel()[ok]) + self.rng.normal(0, self.sig_ang, n)
            e_noisy = np.deg2rad(E.ravel()[ok]) + self.rng.normal(0, self.sig_ang, n)
            d = np.stack([np.cos(e_noisy) * np.cos(a_noisy), np.cos(e_noisy) * np.sin(a_noisy), np.sin(e_noisy)], -1)
            yield (d * r[:, None]).astype(np.float32)
