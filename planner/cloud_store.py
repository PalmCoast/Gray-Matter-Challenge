"""Where object points go as soon as each scan is processed.

Why save as we go (instead of keeping everything in memory)?
  * Memory: a 787 run produces tens of millions of points. Holding them all
    at once could exhaust memory; we only ever hold one chunk.
  * Crash safety: finished scans are already on disk.

Points are filed into 4 m x 4 m floor tiles. At the end each tile is merged
on its own: duplicates closer than the merge voxel (1-1.5 mm, well under the
3 mm scoring tolerance) are averaged into one point, and the result is streamed into one PLY.
"""
import os
import glob
import shutil
import numpy as np

TILE_M = 4.0
PLY_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])


MAX_BLOCK = 12_000_000     # merge at most this many points at once (bounded memory)


def _blocks(xyz, voxel_m):
    """Split a tile into slabs along x, cut only on voxel boundaries, so no
    voxel is split and memory stays bounded however dense the tile is."""
    if len(xyz) <= MAX_BLOCK:
        return [xyz]
    kx = np.floor(xyz[:, 0] / voxel_m).astype(np.int64)
    n = int(np.ceil(len(xyz) / MAX_BLOCK))
    cuts = np.unique(np.quantile(kx, np.linspace(0, 1, n + 1)[1:-1]).astype(np.int64))
    which = np.searchsorted(cuts, kx, side="right")
    return [xyz[which == i] for i in range(len(cuts) + 1)]


def _merge_block(xyz, voxel_m, method):
    """One point per voxel: the mean of its points (or the first one)."""
    if len(xyz) == 0:
        return np.zeros((0, 3), np.float32)
    keys = np.floor(xyz / voxel_m).astype(np.int64)
    keys -= keys.min(0)
    span = keys.max(0) + 1
    flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    del keys
    order = np.argsort(flat, kind="stable")
    flat = flat[order]
    starts = np.flatnonzero(np.r_[True, flat[1:] != flat[:-1]])
    del flat
    if method == "first":
        return xyz[order[starts]].astype(np.float32)
    sums = np.add.reduceat(xyz[order].astype(np.float64), starts, axis=0)
    cnt = np.diff(np.r_[starts, len(order)])[:, None]
    return (sums / cnt).astype(np.float32)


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

    def merge(self, voxel_m, method="mean", keep_raw=False):
        """Merge each tile on its own; returns the list of merged tile files.

        Points are grouped into cubes ("voxels") of voxel_m. Per cube we keep
        either the average of its points ("mean", default since phase 2: where
        several scans overlap, averaging cancels part of the scanner noise) or
        the first point ("first", phase 1). Output per tile: float32 x, y, z.
        keep_raw=True keeps the raw chunks so we can re-merge at other voxel
        sizes (used by tools/voxel_sweep.py).
        """
        merged = []
        tag = "merged_%.2fmm_%s.npy" % (voxel_m * 1000, method)
        for d in sorted(glob.glob(os.path.join(self.dir, "*_*"))):
            files = sorted(glob.glob(os.path.join(d, "c*.npy")))
            if not files:
                continue
            a = np.concatenate([np.load(f) for f in files])
            xyz = np.stack([a["x"], a["y"], a["z"]], 1) if a.dtype.names else np.asarray(a, np.float32)
            del a
            out_pts = np.concatenate([_merge_block(b, voxel_m, method) for b in _blocks(xyz, voxel_m)])
            out = os.path.join(d, tag)
            np.save(out, np.ascontiguousarray(out_pts, dtype=np.float32))
            merged.append(out)
            if not keep_raw:
                for f in files:
                    os.remove(f)
        return merged

    @staticmethod
    def write_ply(merged_files, path, sensor_names=None):
        """One binary little-endian PLY: float32 x, y, z only (12 bytes a point),
        hangar world frame, metres."""
        total = sum(np.load(f, mmap_mode="r").shape[0] for f in merged_files)
        header = ("ply\nformat binary_little_endian 1.0\n"
                  "comment Hangar scan pipeline output, hangar world frame, metres\n"
                  f"element vertex {total}\nproperty float x\nproperty float y\nproperty float z\nend_header\n")
        with open(path, "wb") as f:
            f.write(header.encode("ascii"))
            for m in merged_files:
                np.load(m).astype("<f4").tofile(f)
        return total

    @staticmethod
    def zip_file(path, zip_path):
        """Zipped copy for download (deflate). Float data shrinks only a little,
        but the zip is what browsers and judges handle most easily."""
        import zipfile
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6, allowZip64=True) as z:
            z.write(path, arcname=os.path.basename(path))
        return os.path.getsize(zip_path)
