"""Inspection route planning on a SLAM floor plan. Pure numpy, no ROS, Python 2 or 3,
so it can be tested off the robot.

The robot inspects with a forward-facing camera, so covering the crawlspace means
getting every wall and every patch of floor into the camera's view, close enough for
the detector:

  walls (occupied cells next to free space)  from 0.7-1.6 m: termite tubes need real
                                             depth, and the depth camera starts at 0.6 m
  floor (free cells)                         from 0.35-1.0 m: droppings are small

within the middle of the camera's field of view, with a clear line of sight on the map.

Plan.make() picks standing spots and headings that see what hasn't been seen yet
(greedy weighted set cover; spots that end up adding little are dropped), then orders
them into a short route from the robot to the entrance (nearest neighbour, improved with
2-opt, on walking distances over the map). Walls and the floor along their base weigh
most: that's where termite tubes, droppings and burrows are. Open floor weighs little,
because the camera sees most of it while walking between spots; whatever it misses is
picked up when the inspector plans again.

Everything works on a coarse grid (default 0.1 m) aligned to whole multiples of its
resolution in the map frame, so a cell keeps its key while SLAM's map grows. Keys are
single integers (see key()), which is how Coverage remembers what the camera has seen.
"""
from __future__ import division

import heapq
import math

import numpy as np

FREE, OCCUPIED, UNKNOWN = 0, 1, 2
KEY_OFFSET, KEY_SPAN = 50000, 100000  # cell keys: (I + offset) * span + (J + offset)


def key(i, j):
    """Integer key of absolute grid cell (i, j) (numpy arrays work too)."""
    return (np.asarray(i, dtype=np.int64) + KEY_OFFSET) * KEY_SPAN + (np.asarray(j, dtype=np.int64) + KEY_OFFSET)


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


class Params(object):
    """Planner settings. Distances in metres, angles in radians."""
    res = 0.1                    # planning grid
    camera_offset = 0.11         # the camera is this far ahead of the robot's centre
    fov = math.radians(48)       # part of the camera's 58 deg view that counts as "seen"
    ray_step = math.radians(3)
    floor_range = (0.35, 1.0)    # distance from the camera
    wall_range = (0.7, 1.6)
    wall_weight = 3.0            # walls and piers: termite tubes
    base_weight = 2.0            # floor along their base: rodents run along walls, so
    base_width = 0.35            #   droppings and burrows collect there
    floor_weight = 0.15          # open floor: mostly seen while walking between spots
    travel_clearance = 0.25      # robot centre to the nearest obstacle when walking
    view_clearance = 0.35        # ... when standing at a spot
    unknown_clearance = 0.15     # spots stay this far from unmapped space
    lattice = 3                  # candidate spots every 3 cells
    headings = 16
    min_gain = 20.0              # a spot must newly see at least this much (weighted cells)
    max_spots = 80
    turn_cost = 0.15             # metres of walking that cost the same as turning 1 rad
    keep_out_x = None            # map x below this is outside the crawlspace (None: no limit)
    avoid_radius = 0.3           # no spots this close to ones that couldn't be reached

    def __init__(self, **overrides):
        for name, value in overrides.items():
            if not hasattr(Params, name):
                raise TypeError("unknown planner parameter %r" % name)
            setattr(self, name, value)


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
    resampled onto the planning grid, plus what the planner derives from it."""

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

    # ---------------------------------------------------------------- geometry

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


class Spot(object):
    """A place to stand and look: map pose, plus the target cells it should newly see."""

    def __init__(self, x, y, yaw, keys, weights):
        self.x, self.y, self.yaw = x, y, yaw
        self.keys, self.weights = keys, weights

    def gain(self, seen):
        """Weighted amount of its targets not yet in the set of seen keys."""
        return float(sum(w for k, w in zip(self.keys.tolist(), self.weights.tolist()) if k not in seen))


class Plan(object):
    """An ordered route of spots, and how much of the crawlspace it covers."""

    def __init__(self, spots, length, stats):
        self.spots, self.length, self.stats = spots, length, stats

    @staticmethod
    def make(grid, robot, home, seen=(), avoid=()):
        """robot, home: (x, y, yaw) in the map frame. seen: keys the camera has already
        seen. avoid: (x, y) of spots that couldn't be reached last time."""
        p = grid.p
        seen_mask = np.in1d(grid.keys, np.fromiter(seen, dtype=np.int64, count=len(seen)))
        start = grid.nearest(grid.traversable, robot[0], robot[1])
        stats = grid_stats(grid, seen_mask)
        if start is None:
            return Plan([], 0.0, dict(stats, error="the robot isn't on open, mapped floor"))
        reach = np.isfinite(grid.dijkstra(start)).reshape(grid.ny, grid.nx)

        # Candidate spots on a fixed lattice, so they don't shift as the map grows
        lattice = ((((np.arange(grid.ny) + grid.j0) % p.lattice) == 0)[:, None]
                   & (((np.arange(grid.nx) + grid.i0) % p.lattice) == 0)[None, :])
        cand = grid.standable & reach & lattice
        for ax, ay in avoid:
            near = ((grid.xc[None, :] - ax) ** 2 + (grid.yc[:, None] - ay) ** 2) < p.avoid_radius ** 2
            cand &= ~near
        cj, ci = np.nonzero(cand)
        positions = np.column_stack([grid.xc[ci], grid.yc[cj]])

        sets, poses = [], []
        weight = grid.weight * ~seen_mask
        for h in range(p.headings):
            yaw = 2 * math.pi * h / p.headings
            if not len(positions):
                break
            pose, cells = grid.view(positions, yaw)
            useful = weight[cells] > 0
            pose, cells = pose[useful], cells[useful]
            bounds = np.searchsorted(pose, np.arange(len(positions) + 1))
            for k in range(len(positions)):
                s = cells[bounds[k]:bounds[k + 1]]
                if s.size and weight[s].sum() >= p.min_gain:
                    sets.append(s)
                    poses.append((positions[k][0], positions[k][1], yaw))

        chosen = greedy_cover(sets, weight, p.min_gain, p.max_spots)
        spots = [Spot(poses[k][0], poses[k][1], poses[k][2], grid.keys[sets[k]], weight[sets[k]]) for k in chosen]
        covered = seen_mask.copy()
        for k in chosen:
            covered[sets[k]] = True
        stats.update(grid_stats(grid, covered, prefix="planned_"))
        if not spots:
            return Plan([], 0.0, stats)
        order, length = order_route(grid, spots, robot, home)
        return Plan([spots[k] for k in order], length, stats)


def grid_stats(grid, seen_mask, prefix=""):
    walls, floor = grid.wall_target.ravel(), grid.floor_target.ravel()
    return {prefix + "walls": float((walls & seen_mask).sum()) / max(1, walls.sum()),
            prefix + "floor": float((floor & seen_mask).sum()) / max(1, floor.sum())}


def greedy_cover(sets, weight, min_gain, max_spots):
    """Indices of sets chosen greedily by weighted new coverage (lazy evaluation: a set's
    gain can only shrink), then with sets whose own contribution ended up small removed."""
    covered = np.zeros(weight.size, dtype=bool)
    heap = [(-float(weight[s].sum()), k) for k, s in enumerate(sets)]
    heapq.heapify(heap)
    chosen = []
    while heap and len(chosen) < max_spots:
        _, k = heapq.heappop(heap)
        s = sets[k]
        gain = float(weight[s][~covered[s]].sum())
        if gain < min_gain:
            continue
        if heap and gain < -heap[0][0] - 1e-9:
            heapq.heappush(heap, (-gain, k))
            continue
        chosen.append(k)
        covered[s] = True
    count = np.zeros(weight.size, dtype=np.int32)
    for k in chosen:
        count[sets[k]] += 1
    for k in reversed(list(chosen)):
        s = sets[k]
        if float(weight[s[count[s] == 1]].sum()) < min_gain / 2:
            count[s] -= 1
            chosen.remove(k)
    return chosen


def order_route(grid, spots, robot, home):
    """Visiting order for spots, starting at the robot and ending at home, and the route's
    walking length. Unreachable pairs get a large finite cost so ordering still works."""
    p = grid.p
    nodes = [robot] + [(s.x, s.y, s.yaw) for s in spots] + [home]
    cells = [grid.nearest(grid.traversable, x, y) for x, y, _ in nodes]
    n = len(nodes)
    walk = np.full((n, n), 1e3)
    for a in range(n):
        if cells[a] is None:
            continue
        dist = grid.dijkstra(cells[a])
        for b in range(n):
            if cells[b] is not None and np.isfinite(dist[cells[b]]):
                walk[a, b] = dist[cells[b]]
    walk = np.minimum(walk, walk.T)
    cost = walk + p.turn_cost * np.array([[angle_diff(nodes[a][2], nodes[b][2]) for b in range(n)] for a in range(n)])

    route, left = [0], set(range(1, n - 1))
    while left:
        nxt = min(left, key=lambda b: cost[route[-1], b])
        route.append(nxt)
        left.remove(nxt)
    route.append(n - 1)
    improved, rounds = True, 0
    while improved and rounds < 50:
        improved, rounds = False, rounds + 1
        for i in range(1, len(route) - 2):
            for k in range(i + 1, len(route) - 1):
                a, b, c, d = route[i - 1], route[i], route[k], route[k + 1]
                if cost[a, c] + cost[b, d] < cost[a, b] + cost[c, d] - 1e-6:
                    route[i:k + 1] = route[i:k + 1][::-1]
                    improved = True
    length = float(sum(walk[route[k], route[k + 1]] for k in range(len(route) - 1)))
    return [k - 1 for k in route[1:-1]], length


class Coverage(object):
    """What the camera has seen so far, as a set of grid cell keys."""

    def __init__(self):
        self.seen = set()

    def mark(self, grid, x, y, yaw):
        _, cells = grid.view([(x, y)], yaw)
        cells = cells[grid.target[cells]]
        self.seen.update(grid.keys[cells].tolist())

    def mask(self, grid):
        return np.in1d(grid.keys, np.fromiter(self.seen, dtype=np.int64, count=len(self.seen)))
