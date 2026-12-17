import math


def position_error(actual, target):
    return math.dist(actual[:2], target)


class MissionManager:

    def __init__(self, waypoints, goal_tolerance, sign_x=-1.0, sign_y=-1.0):
        self.waypoints = list(waypoints)
        self.goal_tolerance = goal_tolerance
        self.sign_x = sign_x
        self.sign_y = sign_y
        self.targets = []
        self.index = 0

    def set_home(self, x0, y0):
        self.targets = [(x0 + self.sign_x * dx, y0 + self.sign_y * dy) for dx, dy in self.waypoints]
        self.index = 0
        return self.targets

    @property
    def number(self):
        return self.index + 1

    @property
    def current_target(self):
        return self.targets[self.index]

    def is_complete(self):
        return bool(self.targets) and self.index >= len(self.targets)

    def is_reached(self, position):
        return position_error(position, self.current_target) <= self.goal_tolerance

    def complete_current(self, position):
        err = position_error(position, self.current_target)
        self.index += 1
        return err
