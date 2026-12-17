import math


class PathFollower:

    def __init__(self, max_speed=0.6, goal_tolerance=0.2, kp=1.2, min_speed=0.12,
                 altitude_gain=0.8, max_vertical_speed=0.3):
        self.max_speed = max_speed
        self.goal_tolerance = goal_tolerance
        self.kp = kp
        self.min_speed = min_speed
        self.altitude_gain = altitude_gain
        self.max_vertical_speed = max_vertical_speed

    def altitude_command(self, z, target_z):
        vz = (target_z - z) * self.altitude_gain
        return max(-self.max_vertical_speed, min(self.max_vertical_speed, vz))

    def compute_velocity(self, position, target, yaw):
        dx = target[0] - position[0]
        dy = target[1] - position[1]
        dist = math.hypot(dx, dy)
        vz = self.altitude_command(position[2], target[2])
        if dist <= self.goal_tolerance:
            return 0.0, 0.0, vz, dist
        speed = max(self.min_speed, min(self.max_speed, self.kp * dist))
        vx_w = dx / dist * speed
        vy_w = dy / dist * speed
        vx = vx_w * math.cos(yaw) + vy_w * math.sin(yaw)
        vy = vx_w * math.sin(yaw) - vy_w * math.cos(yaw)
        return vx, vy, vz, dist
