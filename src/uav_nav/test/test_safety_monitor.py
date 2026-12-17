import math

import pytest

from uav_nav.safety_monitor import SafetyMonitor, path_ahead


def scan(monitor, ranges, in_flight=True):
    monitor.update_scan(ranges, 0.1, 10.0, -math.pi, 2 * math.pi / len(ranges), in_flight)


def test_invalid_ranges_are_ignored():
    m = SafetyMonitor()
    scan(m, [math.inf, 0.05, 20.0, math.nan, 1.5, 3.0, math.inf, math.inf])
    assert m.nearest == pytest.approx(1.5)
    assert len(m.points) == 2


def test_min_distance_is_counted_only_in_flight():
    m = SafetyMonitor()
    scan(m, [0.3] * 8, in_flight=False)
    assert m.min_distance == math.inf
    scan(m, [0.9] * 8)
    scan(m, [1.2] * 8)
    assert m.min_distance == pytest.approx(0.9)


def test_obstacle_ahead_only_inside_stop_distance_and_sector():
    m = SafetyMonitor(stop_distance=0.52, sector_half_angle_deg=30.0)
    ranges = [5.0] * 8
    ranges[4] = 0.4
    scan(m, ranges)
    assert m.obstacle_ahead(0.0)
    assert not m.obstacle_ahead(math.pi / 2)
    assert not m.obstacle_ahead(None)
    ranges[4] = 0.6
    scan(m, ranges)
    assert not m.obstacle_ahead(0.0)


def test_repulsion_pushes_away_from_nearest_obstacle():
    m = SafetyMonitor(stop_distance=0.5, soft_distance=0.8, repulsion_speed=0.25)
    ranges = [5.0] * 8
    ranges[4] = 0.5
    scan(m, ranges)
    vx, vy = m.repulsion()
    assert vx == pytest.approx(-0.25) and vy == pytest.approx(0.0, abs=1e-9)
    scan(m, [5.0] * 8)
    assert m.repulsion() == (0.0, 0.0)


def test_world_points_use_drone_pose():
    m = SafetyMonitor()
    ranges = [5.0] * 8
    ranges[4] = 1.0
    scan(m, ranges)
    x, y = m.world_points((2.0, 3.0, math.pi / 2))[4]
    assert (x, y) == pytest.approx((2.0, 4.0))


def test_path_too_close_to_new_obstacle():
    m = SafetyMonitor()
    path = [(0.0, 0.0), (4.0, 0.0)]
    assert m.path_too_close(path, [(2.0, 0.5)], 0.7)
    assert not m.path_too_close(path, [(2.0, 0.8)], 0.7)
    assert not m.path_too_close(path, [(5.0, 0.0)], 0.7)


def test_path_ahead_is_cut_at_lookahead():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 5.0)]
    assert path_ahead(path, 3.0) == pytest.approx([(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)])
    assert path_ahead(path, 10.0) == path
