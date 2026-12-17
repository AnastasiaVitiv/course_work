import math


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def project_on_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    t = 0.0 if length_sq == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length_sq))
    return t, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def path_ahead(path, length):
    out = [path[0]]
    for a, b in zip(path, path[1:]):
        seg = math.dist(a, b)
        if seg >= length:
            t = length / seg
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            return out
        out.append(b)
        length -= seg
    return out


class SafetyMonitor:

    def __init__(self, stop_distance=0.52, soft_distance=0.75, sector_half_angle_deg=30.0, repulsion_speed=0.25):
        self.stop_distance = stop_distance
        self.soft_distance = soft_distance
        self.sector_half_angle = math.radians(sector_half_angle_deg)
        self.repulsion_speed = repulsion_speed
        self.min_distance = math.inf
        self.points = []

    def update_scan(self, ranges, range_min, range_max, angle_min, angle_increment, in_flight):
        self.points = [(r, angle_min + i * angle_increment)
                       for i, r in enumerate(ranges) if range_min < r < range_max]
        if in_flight and self.points:
            self.min_distance = min(self.min_distance, self.nearest)

    @property
    def nearest(self):
        return min((r for r, _ in self.points), default=math.inf)

    def obstacle_ahead(self, heading):
        return heading is not None and any(
            r < self.stop_distance and abs(wrap_angle(a - heading)) <= self.sector_half_angle
            for r, a in self.points)

    def repulsion(self):
        if not self.points:
            return 0.0, 0.0
        r, a = min(self.points)
        if r >= self.soft_distance:
            return 0.0, 0.0
        k = min(1.0, (self.soft_distance - r) / (self.soft_distance - self.stop_distance))
        return -self.repulsion_speed * k * math.cos(a), -self.repulsion_speed * k * math.sin(a)

    def world_points(self, pose):
        x, y, yaw = pose
        return [(x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)) for r, a in self.points]

    def path_too_close(self, path, points, margin):
        return any(project_on_segment(p, a, b)[1] < margin for a, b in zip(path, path[1:]) for p in points)
