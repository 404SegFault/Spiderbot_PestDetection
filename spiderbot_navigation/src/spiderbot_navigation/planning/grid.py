"""Grid: the floor plan on the planning grid, and what the camera can see from where."""
from __future__ import absolute_import, division

import heapq
import math

import numpy as np

FREE, OCCUPIED, UNKNOWN = 0, 1, 2
KEY_OFFSET, KEY_SPAN = 50000, 100000  # cell keys: (I + offset) * span + (J + offset)


def key(i, j):
    """Integer key of absolute grid cell (i, j) (numpy arrays work too). A cell keeps its key
    while SLAM's map grows, which is how Coverage remembers what the camera has seen."""
    return (np.asarray(i, dtype=np.int64) + KEY_OFFSET) * KEY_SPAN + (np.asarray(j, dtype=np.int64) + KEY_OFFSET)


def dilate(mask, radius_cells):
    """Cells within radius_cells (cell-centre distance) of any True cell."""
    out = mask.copy()
    ny, nx = mask.shape
    r = int(math.floor(radius_cells + 1e-9))
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            if (di or dj) and di * di + dj * dj <= radius_cells * radius_cells + 1e-9:
                out[max(0, dj):ny - max(0, -dj), max(0, di):nx - max(0, -di)] |= \
                    mask[max(0, -dj):ny - max(0, dj), max(0, -di):nx - max(0, di)]
    return out


class Grid(object):
    """The floor plan (nav_msgs/OccupancyGrid values: -1 unknown, 0 free, 100 occupied)
    resampled onto the planning grid, plus what the planner derives from it:

      cls            FREE, OCCUPIED or UNKNOWN per cell
      traversable    where the robot's centre can walk
      standable      where it can stand to look (further from obstacles and the unknown)
      wall_target    walls and piers the camera should see (occupied cells beside floor)
      floor_target   floor the camera should see
      weight         how much seeing each cell is worth (flat, see Params)
      keys           each cell's key() (flat)

    The grid is aligned to whole multiples of its resolution in the map frame; i0, j0 are
    the absolute indices of its corner cell. Arrays are indexed [j, i] (row = y)."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y, params):
        p = self.p = params
        fine = np.asarray(data, dtype=np.int16).reshape(height, width)
        known = fine >= 0
        if not known.any():
            raise ValueError("the map has no known cells yet")
        rows, cols = np.nonzero(known)
        r0, r1, c0, c1 = rows.min(), rows.max() + 1, cols.min(), cols.max() + 1
        fine = fine[r0:r1, c0:c1]
        ci = np.floor((origin_x + (np.arange(c0, c1) + 0.5) * resolution) / p.res).astype(int)
        cj = np.floor((origin_y + (np.arange(r0, r1) + 0.5) * resolution) / p.res).astype(int)
        margin = 2  # an unknown border: no traversable cell touches the edge
        self.i0, self.j0 = int(ci.min()) - margin, int(cj.min()) - margin
        self.nx, self.ny = int(ci.max()) - self.i0 + 1 + margin, int(cj.max()) - self.j0 + 1 + margin
        jj, ii = np.meshgrid(cj - self.j0, ci - self.i0, indexing="ij")
        counts = {}
        for name, mask in (("occ", fine >= 65), ("free", (fine >= 0) & (fine <= 25)), ("unknown", fine < 0)):
            counts[name] = np.zeros((self.ny, self.nx), dtype=np.int32)
            np.add.at(counts[name], (jj, ii), mask.astype(np.int32))
        cls = np.full((self.ny, self.nx), UNKNOWN, dtype=np.int8)
        cls[(counts["free"] > 0) & (counts["free"] >= counts["unknown"])] = FREE
        cls[counts["occ"] > 0] = OCCUPIED
        self.cls = cls

        self.xc = (self.i0 + np.arange(self.nx) + 0.5) * p.res  # cell centres
        self.yc = (self.j0 + np.arange(self.ny) + 0.5) * p.res
        if p.keep_out_x is None:
            self.inside = np.ones(cls.shape, dtype=bool)
        else:
            self.inside = np.repeat((self.xc >= p.keep_out_x)[None, :], self.ny, axis=0)

        free, occ, unknown = cls == FREE, cls == OCCUPIED, cls == UNKNOWN
        self.traversable = free & self.inside & ~dilate(occ, p.travel_clearance / p.res)
        self.standable = (self.traversable & ~dilate(occ, p.view_clearance / p.res)
                          & ~dilate(unknown, p.unknown_clearance / p.res))
        beside_free = np.zeros_like(free)
        beside_free[1:, :] |= free[:-1, :]
        beside_free[:-1, :] |= free[1:, :]
        beside_free[:, 1:] |= free[:, :-1]
        beside_free[:, :-1] |= free[:, 1:]
        self.wall_target = occ & beside_free & self.inside
        self.floor_target = free & self.inside
        base = self.floor_target & dilate(occ, p.base_width / p.res)
        self.weight = (np.where(self.wall_target, p.wall_weight, 0.0)
                       + np.where(base, p.base_weight, np.where(self.floor_target, p.floor_weight, 0.0))).ravel()
        self.target = (self.wall_target | self.floor_target).ravel()
        jj, ii = np.mgrid[0:self.ny, 0:self.nx]
        self.keys = key(ii + self.i0, jj + self.j0).ravel()

    def cell(self, x, y):
        """Grid indices (i, j) of a map point; may be outside the grid."""
        return int(math.floor(x / self.p.res)) - self.i0, int(math.floor(y / self.p.res)) - self.j0

    def centre(self, flat):
        j, i = divmod(int(flat), self.nx)
        return float(self.xc[i]), float(self.yc[j])

    def nearest(self, mask, x, y, max_cells=8):
        """Flat index of the mask cell nearest (x, y), or None."""
        i, j = self.cell(x, y)
        best = None
        for dj in range(-max_cells, max_cells + 1):
            for di in range(-max_cells, max_cells + 1):
                ii, jj = i + di, j + dj
                if 0 <= ii < self.nx and 0 <= jj < self.ny and mask[jj, ii]:
                    d = di * di + dj * dj
                    if best is None or d < best[0]:
                        best = (d, jj * self.nx + ii)
        return None if best is None else best[1]

    def stats(self, seen_mask, prefix=""):
        """Fraction of the wall and floor targets in seen_mask (flat bool array):
        {prefix + "walls": 0-1, prefix + "floor": 0-1}."""
        walls, floor = self.wall_target.ravel(), self.floor_target.ravel()
        return {prefix + "walls": float((walls & seen_mask).sum()) / max(1, walls.sum()),
                prefix + "floor": float((floor & seen_mask).sum()) / max(1, floor.sum())}

    def view(self, positions, yaw):
        """What the camera sees from robot centres positions (n x 2, map frame) facing yaw:
        (pose index, flat cell index) arrays, without repeats. Includes every visible
        wall and floor cell whether or not it's a target (use self.weight to tell)."""
        p = self.p
        positions = np.asarray(positions, dtype=float).reshape(-1, 2)
        bearings = yaw + np.arange(-p.fov / 2, p.fov / 2 + 1e-9, p.ray_step)
        dist = np.arange(p.res / 2, max(p.floor_range[1], p.wall_range[1]) + 1e-9, p.res / 2)
        cam = positions + p.camera_offset * np.array([math.cos(yaw), math.sin(yaw)])
        px = cam[:, 0, None, None] + dist[None, None, :] * np.cos(bearings)[None, :, None]
        py = cam[:, 1, None, None] + dist[None, None, :] * np.sin(bearings)[None, :, None]
        i = np.floor(px / p.res).astype(int) - self.i0
        j = np.floor(py / p.res).astype(int) - self.j0
        off = (i < 0) | (i >= self.nx) | (j < 0) | (j >= self.ny)
        i, j = np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)
        cls = np.where(off, UNKNOWN, self.cls[j, i])
        blocked = cls != FREE
        hit = blocked.any(axis=2)
        first = np.where(hit, blocked.argmax(axis=2), dist.size)  # (n, rays)
        steps = np.arange(dist.size)[None, None, :]
        floor = (steps < first[:, :, None]) & (dist >= p.floor_range[0]) & (dist <= p.floor_range[1])
        n, rays = first.shape
        hit_step = np.minimum(first, dist.size - 1)
        hit_cls = cls[np.arange(n)[:, None], np.arange(rays)[None, :], hit_step]  # numpy 1.13: no take_along_axis
        wall = hit & (hit_cls == OCCUPIED) & (dist[hit_step] >= p.wall_range[0]) & (dist[hit_step] <= p.wall_range[1])
        flat = j * self.nx + i
        pose_f, ray_f, step_f = np.nonzero(floor)
        pose_w, ray_w = np.nonzero(wall)
        pose = np.concatenate([pose_f, pose_w])
        cells = np.concatenate([flat[pose_f, ray_f, step_f], flat[pose_w, ray_w, hit_step[pose_w, ray_w]]])
        size = self.nx * self.ny
        combined = np.unique(pose.astype(np.int64) * size + cells)
        return combined // size, combined % size

    def dijkstra(self, start):
        """Walking distance (m) from flat cell start to every cell (inf if unreachable)."""
        trav = self.traversable.ravel().tolist()
        nx, step, diag = self.nx, self.p.res, self.p.res * math.sqrt(2)
        moves = ((1, step), (-1, step), (nx, step), (-nx, step),
                 (nx + 1, diag), (nx - 1, diag), (-nx + 1, diag), (-nx - 1, diag))
        dist = [float("inf")] * len(trav)
        dist[start] = 0.0
        heap = [(0.0, start)]
        while heap:
            d, c = heapq.heappop(heap)
            if d > dist[c]:
                continue
            for move, cost in moves:
                n = c + move
                if trav[n] and d + cost < dist[n]:
                    dist[n] = d + cost
                    heapq.heappush(heap, (d + cost, n))
        return np.array(dist)
