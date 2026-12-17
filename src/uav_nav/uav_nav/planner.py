import heapq
import math
from dataclasses import dataclass

SQRT2 = math.sqrt(2.0)
NEIGHBORS_8 = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2),
]
NEIGHBORS_4 = NEIGHBORS_8[:4]


@dataclass
class PlanResult:
    path: list
    cells: list
    expanded_cells: int
    cardinal_steps: int
    diagonal_steps: int
    goal_snapped: bool


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_steps(cells):
    diagonal = sum(1 for (c0, r0), (c1, r1) in zip(cells, cells[1:]) if c0 != c1 and r0 != r1)
    return len(cells) - 1 - diagonal, diagonal


def nearest_free(grid, cell, radius_m):
    if not grid.is_occupied(*cell):
        return cell
    for r in range(1, max(1, math.ceil(radius_m / grid.resolution)) + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                cand = (cell[0] + dx, cell[1] + dy)
                if not grid.is_occupied(*cand):
                    return cand
    return None


class WeightedAStarPlanner:

    def __init__(self, weight=1.5, allow_diagonal=True, snap_radius_m=2.5):
        self.weight = weight
        self.allow_diagonal = allow_diagonal
        self.snap_radius_m = snap_radius_m

    def heuristic(self, a, b):
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        if not self.allow_diagonal:
            return float(dx + dy)
        return dx + dy + (SQRT2 - 2.0) * min(dx, dy)

    def plan(self, grid, start_xy, goal_xy):
        raw_goal = grid.world_to_grid(*goal_xy)
        start = nearest_free(grid, grid.world_to_grid(*start_xy), self.snap_radius_m)
        goal = nearest_free(grid, raw_goal, self.snap_radius_m)
        if start is None or goal is None:
            return None
        cells, expanded = self.search(grid, start, goal)
        if cells is None:
            return None
        path = [grid.grid_to_world(c, r) for c, r in cells]
        snapped = goal != raw_goal
        if not snapped:
            path[-1] = (goal_xy[0], goal_xy[1])
        cardinal, diagonal = count_steps(cells)
        return PlanResult(path, cells, expanded, cardinal, diagonal, snapped)

    def search(self, grid, start, goal):
        neighbors = NEIGHBORS_8 if self.allow_diagonal else NEIGHBORS_4
        g = {start: 0.0}
        came_from = {}
        closed = set()
        heap = [(self.weight * self.heuristic(start, goal), 0, start)]
        counter = 0
        while heap:
            _, _, current = heapq.heappop(heap)
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                cells = [current]
                while current in came_from:
                    current = came_from[current]
                    cells.append(current)
                return cells[::-1], len(closed)
            cx, cy = current
            for dx, dy, step in neighbors:
                nxt = (cx + dx, cy + dy)
                if grid.is_occupied(*nxt):
                    continue
                if dx and dy and (grid.is_occupied(cx + dx, cy) or grid.is_occupied(cx, cy + dy)):
                    continue
                cost = g[current] + step * grid.cost(*nxt)
                if cost < g.get(nxt, math.inf):
                    g[nxt] = cost
                    came_from[nxt] = current
                    counter += 1
                    heapq.heappush(heap, (cost + self.weight * self.heuristic(nxt, goal), counter, nxt))
        return None, len(closed)

