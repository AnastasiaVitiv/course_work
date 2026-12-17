import math

import pytest

from uav_nav.path_follower import PathFollower


def test_speed_is_limited_by_max_speed_far_from_target():
    vx, vy, _, dist = PathFollower(max_speed=0.6).compute_velocity((0.0, 0.0, 1.5), (5.0, 0.0, 1.5), 0.0)
    assert dist == pytest.approx(5.0)
    assert math.hypot(vx, vy) == pytest.approx(0.6)


def test_speed_does_not_drop_below_min_speed_near_target():
    vx, vy, _, _ = PathFollower(min_speed=0.12).compute_velocity((0.0, 0.0, 1.5), (0.25, 0.0, 1.5), 0.0)
    assert math.hypot(vx, vy) == pytest.approx(0.3)
    vx, vy, _, _ = PathFollower(min_speed=0.12).compute_velocity((0.0, 0.0, 1.5), (0.21, 0.0, 1.5), 0.0)
    assert math.hypot(vx, vy) == pytest.approx(0.252)


def test_stops_inside_goal_tolerance():
    vx, vy, _, dist = PathFollower(goal_tolerance=0.2).compute_velocity((0.0, 0.0, 1.5), (0.2, 0.0, 1.5), 0.0)
    assert (vx, vy) == (0.0, 0.0) and dist == pytest.approx(0.2)


@pytest.mark.parametrize("yaw, expected", [
    (0.0, (0.6, 0.0)),
    (math.pi / 2, (0.0, 0.6)),
    (math.pi, (-0.6, 0.0)),
])
def test_velocity_is_rotated_into_body_frame(yaw, expected):
    vx, vy, _, _ = PathFollower().compute_velocity((0.0, 0.0, 1.5), (5.0, 0.0, 1.5), yaw)
    assert (vx, vy) == pytest.approx(expected, abs=1e-9)


def test_vertical_speed_is_clamped():
    f = PathFollower(altitude_gain=0.8, max_vertical_speed=0.3)
    assert f.altitude_command(0.0, 1.5) == pytest.approx(0.3)
    assert f.altitude_command(3.0, 1.5) == pytest.approx(-0.3)
    assert f.altitude_command(1.4, 1.5) == pytest.approx(0.08)
