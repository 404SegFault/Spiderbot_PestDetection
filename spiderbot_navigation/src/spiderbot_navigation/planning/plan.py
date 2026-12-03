"""Plan: choosing where to stand and look, and the order to visit those spots in."""
from __future__ import absolute_import, division

import heapq
import math

import numpy as np

from spiderbot_navigation.planning.spot import Spot


class Plan(object):
    """An ordered route of spots, its walking length (m), and how much of the crawlspace
    it covers (stats: walls/floor seen already, planned_walls/planned_floor once it's
    walked, 0-1; plus "error" if no route could be planned)."""

    def __init__(self, spots, length, stats):
        self.spots, self.length, self.stats = spots, length, stats

    @staticmethod
    def make(grid, robot, home, seen=(), avoid=()):
        """Plan a route on grid. robot, home: (x, y, yaw) in the map frame. seen: keys the
        camera has already seen. avoid: (x, y) of spots that couldn't be reached last time.

        Picks standing spots and headings that see what hasn't been seen yet (greedy
        weighted set cover), then orders them into a short walk from the robot to home."""
        p = grid.p
        seen_mask = np.in1d(grid.keys, np.fromiter(seen, dtype=np.int64, count=len(seen)))
        start = grid.nearest(grid.traversable, robot[0], robot[1])
        stats = grid.stats(seen_mask)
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
        stats.update(grid.stats(covered, prefix="planned_"))
        if not spots:
            return Plan([], 0.0, stats)
        order, length = order_route(grid, spots, robot, home)
        return Plan([spots[k] for k in order], length, stats)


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


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def order_route(grid, spots, robot, home):
    """Visiting order for spots, starting at the robot and ending at home (nearest
    neighbour, then 2-opt, on walking distances over the map), and the route's walking
    length. Unreachable pairs get a large finite cost so ordering still works."""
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
