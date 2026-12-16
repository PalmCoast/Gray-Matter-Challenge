"""Where object points go as soon as each scan is processed.

Why save as we go (instead of keeping everything in memory)?
  * Memory: a 787 run produces tens of millions of points. Holding them all
    at once could exhaust memory; we only ever hold one chunk.
  * Crash safety: finished scans are already on disk.

Points are filed into 4 m x 4 m floor tiles. At the end each tile is merged
on its own: duplicates closer than the merge voxel (1-1.5 mm, well under the
3 mm scoring tolerance) are dropped, and the result is streamed into one PLY.
"""
import os
import glob
import shutil
import numpy as np

TILE_M = 4.0
PLY_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])


class TiledCloudStore:
    def __init__(self, work_dir):
        self.dir = os.path.join(work_dir, "tiles")
        if os.path.exists(self.dir):
            shutil.rmtree(self.dir)
        os.makedirs(self.dir)
        self.counter = 0
        self.raw_points = 0

    def add(self, pts_world, sensor_index):
        if len(pts_world) == 0:
            return
        self.raw_points += len(pts_world)
        ix = np.floor(pts_world[:, 0] / TILE_M).astype(int)
        iy = np.floor(pts_world[:, 1] / TILE_M).astype(int)
        tiles, inv = np.unique(np.stack([ix, iy], 1), axis=0, return_inverse=True)
        inv = inv.ravel()
        order = np.argsort(inv, kind="stable")
        inv_s, pts_s = inv[order], pts_world[order]
        cuts = np.flatnonzero(np.diff(inv_s)) + 1
        for idx, part in zip(np.split(inv_s, cuts), np.split(pts_s, cuts)):
            tx, ty = tiles[idx[0]]
            d = os.path.join(self.dir, f"{tx}_{ty}")
            os.makedirs(d, exist_ok=True)
            arr = np.empty(len(part), PLY_DTYPE)
            arr["x"], arr["y"], arr["z"] = part[:, 0], part[:, 1], part[:, 2]
            arr["sensor"] = sensor_index
            np.save(os.path.join(d, f"c{self.counter:07d}.npy"), arr)
            self.counter += 1

    def merge(self, voxel_m):
        """Merge each tile (drop near-duplicates); returns list of merged tile files."""
        merged = []
        for d in sorted(glob.glob(os.path.join(self.dir, "*_*"))):
            parts = [np.load(f) for f in sorted(glob.glob(os.path.join(d, "c*.npy")))]
            if not parts:
                continue
            a = np.concatenate(parts)
            xyz = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)
            keys = np.floor(xyz / voxel_m).astype(np.int64)
            keys -= keys.min(0)
            span = keys.max(0) + 1
            flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
            _, first = np.unique(flat, return_index=True)
            out = os.path.join(d, "merged.npy")
            np.save(out, a[np.sort(first)])
            merged.append(out)
            for f in glob.glob(os.path.join(d, "c*.npy")):
                os.remove(f)
        return merged

    @staticmethod
    def write_ply(merged_files, path, sensor_names):
        total = sum(np.load(f, mmap_mode="r").shape[0] for f in merged_files)
        header = ("ply\nformat binary_little_endian 1.0\n"
                  "comment Hangar scan pipeline output, hangar world frame, metres\n"
                  + "".join(f"comment sensor {i} = {n}\n" for i, n in enumerate(sensor_names))
                  + f"element vertex {total}\nproperty float x\nproperty float y\nproperty float z\n"
                  "property uchar sensor\nend_header\n")
        with open(path, "wb") as f:
            f.write(header.encode("ascii"))
            for m in merged_files:
                np.load(m).tofile(f)
        return total
