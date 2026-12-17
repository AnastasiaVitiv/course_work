import math

import pytest

from helpers import make_grid
from uav_nav.cell_map import OccupancyGridMap


def test_world_grid_conversion_formulas_5_and_6():
    grid = OccupancyGridMap([0] * 100, 10, 10, 0.1, -2.0, 3.0)
    assert grid.world_to_grid(-2.0, 3.0) == (0, 0)
    assert grid.world_to_grid(-1.55, 3.27) == (4, 2)
    assert grid.grid_to_world(4, 2) == pytest.approx((-1.55, 3.25))
    for col, row in [(0, 0), (3, 7), (9, 9)]:
        assert grid.world_to_grid(*grid.grid_to_world(col, row)) == (col, row)


def test_out_of_bounds_is_occupied():
    grid = make_grid(5, 5)
    assert grid.is_occupied(-1, 0) and grid.is_occupied(0, 5)
    assert not grid.is_occupied(2, 2)


@pytest.mark.parametrize("margin", [0.6, 0.7, 0.8])
def test_every_free_cell_is_at_least_margin_from_obstacle(margin):
    n, res = 60, 0.1
    obstacle = (30, 30)
    grid = make_grid(n, n, [obstacle], res, margin)
    edge_x = (obstacle[0] * res, (obstacle[0] + 1) * res)
    edge_y = (obstacle[1] * res, (obstacle[1] + 1) * res)
    for row in range(n):
        for col in range(n):
            if grid.is_occupied(col, row):
                continue
            x, y = grid.grid_to_world(col, row)
            dx = max(edge_x[0] - x, 0.0, x - edge_x[1])
            dy = max(edge_y[0] - y, 0.0, y - edge_y[1])
            assert math.hypot(dx, dy) >= margin


def test_inflation_radius_matches_margin():
    grid = make_grid(41, 41, [(20, 20)], margin=0.5)
    assert grid.is_occupied(25, 20) and not grid.is_occupied(26, 20)
    assert grid.is_occupied(20, 15) and not grid.is_occupied(20, 14)


def test_unknown_cells_are_kept_and_cost_more():
    grid = make_grid(10, 10, unknown=[(5, 5)])
    assert not grid.is_occupied(5, 5)
    assert grid.cost(5, 5) == 2.5 and grid.cost(4, 4) == 1.0


def test_extend_keeps_inflation_at_old_map_edge():
    grid = make_grid(10, 10, [(0, 5)], margin=0.3)
    grid.extend_to_cover([(-1.0, 0.5)], pad=0.5)
    col, row = grid.world_to_grid(-0.15, 0.55)
    assert grid.is_occupied(col, row)
    assert grid.raw[grid.world_to_grid(-1.0, 0.5)[::-1]] == -1


def test_line_of_sight_and_blocked_path():
    grid = make_grid(20, 20, [(10, r) for r in range(20)])
    assert grid.line_of_sight((0.25, 0.25), (0.85, 1.85))
    assert not grid.line_of_sight((0.25, 1.05), (1.85, 1.05))
    assert grid.path_blocked([(0.25, 1.05), (0.55, 1.05), (1.85, 1.05)])
    assert not grid.path_blocked([(0.25, 0.25), (0.85, 1.85)])


def test_lidar_points_are_added_and_inflated():
    grid = make_grid(40, 40, margin=0.3)
    assert not grid.near_obstacle(2.05, 2.05)
    grid.add_obstacles([(2.05, 2.05), (100.0, 100.0)])
    assert grid.raw[20, 20] == 100
    assert grid.is_occupied(23, 20) and not grid.is_occupied(24, 20)
    assert grid.near_obstacle(2.2, 2.2) and not grid.near_obstacle(2.4, 2.05)
