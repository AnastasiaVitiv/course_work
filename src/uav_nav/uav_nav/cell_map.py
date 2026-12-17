import math

import numpy as np

OCCUPIED = 50
UNKNOWN = -1


def inflate_obstacles(grid, resolution, radius):
    occupied = grid >= OCCUPIED
    inflated = grid.copy()
    if radius <= 0.0 or not occupied.any():
        return inflated
    h, w = grid.shape
    n = int(math.ceil(radius / resolution)) + 1
    mask = np.zeros_like(occupied)
    for dy in range(-n, n + 1):
        for dx in range(-n, n + 1):
            gap = resolution * math.hypot(max(abs(dx) - 1, 0), max(abs(dy) - 1, 0))
            if gap >= radius or abs(dy) >= h or abs(dx) >= w:
                continue
            dst_y = slice(max(dy, 0), h + min(dy, 0))
            src_y = slice(max(-dy, 0), h - max(dy, 0))
            dst_x = slice(max(dx, 0), w + min(dx, 0))
            src_x = slice(max(-dx, 0), w - max(dx, 0))
            mask[dst_y, dst_x] |= occupied[src_y, src_x]
    inflated[mask] = 100
    return inflated


class OccupancyGridMap:

    def __init__(self, data, width, height, resolution, origin_x, origin_y,
                 inflation_radius=0.7, unknown_cost=2.5):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.inflation_radius = inflation_radius
        self.unknown_cost = unknown_cost
        self.raw = np.array(data, dtype=np.int16).reshape((height, width))
        self.grid = inflate_obstacles(self.raw, resolution, inflation_radius)

    def world_to_grid(self, x, y):
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return col, row

    def grid_to_world(self, col, row):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def is_occupied(self, col, row):
        return not self.in_bounds(col, row) or self.grid[row, col] >= OCCUPIED

    def cost(self, col, row):
        return self.unknown_cost if self.grid[row, col] == UNKNOWN else 1.0

    def line_of_sight(self, a, b):
        steps = max(2, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.resolution * 0.5))))
        for i in range(steps + 1):
            t = i / steps
            if self.is_occupied(*self.world_to_grid(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))):
                return False
        return True

    def path_blocked(self, path):
        return any(not self.line_of_sight(a, b) for a, b in zip(path, path[1:]))

    def near_obstacle(self, x, y, cells=2):
        col, row = self.world_to_grid(x, y)
        window = self.raw[max(row - cells, 0):row + cells + 1, max(col - cells, 0):col + cells + 1]
        return bool((window >= OCCUPIED).any())

    def add_obstacles(self, points):
        for x, y in points:
            col, row = self.world_to_grid(x, y)
            if self.in_bounds(col, row):
                self.raw[row, col] = 100
        self.grid = inflate_obstacles(self.raw, self.resolution, self.inflation_radius)

    def extend_to_cover(self, points, pad):
        res = self.resolution
        max_x = self.origin_x + self.width * res
        max_y = self.origin_y + self.height * res
        left = max(0, math.ceil((self.origin_x - min(p[0] - pad for p in points)) / res))
        bottom = max(0, math.ceil((self.origin_y - min(p[1] - pad for p in points)) / res))
        right = max(0, math.ceil((max(p[0] + pad for p in points) - max_x) / res))
        top = max(0, math.ceil((max(p[1] + pad for p in points) - max_y) / res))
        if not (left or bottom or right or top):
            return
        raw = np.full((self.height + bottom + top, self.width + left + right), UNKNOWN, dtype=np.int16)
        raw[bottom:bottom + self.height, left:left + self.width] = self.raw
        self.origin_x -= left * res
        self.origin_y -= bottom * res
        self.height, self.width = raw.shape
        self.raw = raw
        self.grid = inflate_obstacles(raw, res, self.inflation_radius)
