import math

import pytest

from helpers import make_grid
from uav_nav.planner import WeightedAStarPlanner, count_steps, path_length


def test_octile_heuristic():
    p = WeightedAStarPlanner()
    assert p.heuristic((0, 0), (3, 0)) == pytest.approx(3.0)
    assert p.heuristic((0, 0), (3, 3)) == pytest.approx(3 * math.sqrt(2))
    assert p.heuristic((0, 0), (5, 2)) == pytest.approx(3 + 2 * math.sqrt(2))


def test_straight_diagonal_path_on_free_grid():
    grid = make_grid(20, 20)
    result = WeightedAStarPlanner().plan(grid, (0.05, 0.05), (1.05, 1.05))
    assert result.cells[0] == (0, 0) and result.cells[-1] == (10, 10)
    assert count_steps(result.cells) == (0, 10)
    assert result.path[-1] == (1.05, 1.05)
    assert path_length(result.path) == pytest.approx(math.sqrt(2), abs=1e-9)


def test_path_goes_around_wall():
    wall = [(10, r) for r in range(0, 15)]
    grid = make_grid(20, 20, wall)
    result = WeightedAStarPlanner().plan(grid, (0.55, 0.55), (1.55, 0.55))
    assert result is not None
    assert not set(result.cells) & set(wall)
    assert max(r for _, r in result.cells) >= 15


def test_no_diagonal_through_obstacle_corner():
    grid = make_grid(10, 10, [(1, 0), (0, 1)])
    assert WeightedAStarPlanner().plan(grid, (0.05, 0.05), (0.15, 0.15)) is None


def test_no_corner_cutting_around_single_block():
    grid = make_grid(10, 10, [(5, 5)])
    cells = WeightedAStarPlanner().plan(grid, (0.45, 0.45), (0.65, 0.65)).cells
    for (c0, r0), (c1, r1) in zip(cells, cells[1:]):
        if c0 != c1 and r0 != r1:
            assert (c1, r0) != (5, 5) and (c0, r1) != (5, 5)


def test_no_path_returns_none():
    box = [(c, 3) for c in range(3, 8)] + [(c, 7) for c in range(3, 8)]
    box += [(3, r) for r in range(3, 8)] + [(7, r) for r in range(3, 8)]
    grid = make_grid(12, 12, box)
    assert WeightedAStarPlanner(snap_radius_m=0.0).plan(grid, (0.05, 0.05), (0.55, 0.55)) is None


def test_weight_reduces_expanded_cells():
    wall = [(15, r) for r in range(5, 30)]
    grid = make_grid(40, 40, wall)
    plain = WeightedAStarPlanner(weight=1.0).plan(grid, (0.25, 1.75), (3.55, 1.75))
    weighted = WeightedAStarPlanner(weight=1.5).plan(grid, (0.25, 1.75), (3.55, 1.75))
    assert weighted.expanded_cells < plain.expanded_cells
    assert path_length(weighted.path) <= 1.5 * path_length(plain.path)


def test_four_neighbours_mode_has_no_diagonal_steps():
    grid = make_grid(20, 20)
    result = WeightedAStarPlanner(allow_diagonal=False).plan(grid, (0.05, 0.05), (1.05, 1.05))
    assert count_steps(result.cells) == (20, 0)


def test_goal_inside_obstacle_snaps_to_nearest_free_cell():
    grid = make_grid(20, 20, [(10, 10)], margin=0.2)
    result = WeightedAStarPlanner().plan(grid, (0.05, 0.05), (1.05, 1.05))
    assert result.goal_snapped
    assert not grid.is_occupied(*result.cells[-1])


def test_start_without_free_cell_nearby_returns_none():
    grid = make_grid(20, 20, [(c, r) for c in range(20) for r in range(10)])
    assert WeightedAStarPlanner(snap_radius_m=0.3).plan(grid, (1.05, 0.25), (1.05, 1.55)) is None


def test_path_length_of_single_point_is_zero():
    assert path_length([(1.0, 1.0)]) == 0.0
