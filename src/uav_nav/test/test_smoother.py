import pytest

from helpers import make_grid
from uav_nav.smoother import count_turns, smooth_path

ZIGZAG = [(0.5 + 0.1 * i, 0.5 + (0.1 if i % 2 else 0.0)) for i in range(20)]
WALL = [(20, r) for r in range(30)]
DETOUR = [(0.5, 0.5), (1.0, 3.2), (1.5, 3.2), (1.95, 3.4), (2.3, 3.2), (3.0, 2.0), (3.5, 0.5)]


def test_none_mode_keeps_path():
    assert smooth_path(ZIGZAG, make_grid(40, 40), "none") == ZIGZAG


def test_free_space_collapses_to_straight_line():
    assert smooth_path(ZIGZAG, make_grid(40, 40)) == [ZIGZAG[0], ZIGZAG[-1]]


def test_converged_is_not_longer_than_one_pass_and_keeps_line_of_sight():
    grid = make_grid(40, 40, WALL)
    one = smooth_path(DETOUR, grid, "one_pass")
    full = smooth_path(DETOUR, grid, "until_converged")
    assert len(full) <= len(one) < len(DETOUR)
    assert full[0] == DETOUR[0] and full[-1] == DETOUR[-1]
    assert all(grid.line_of_sight(a, b) for a, b in zip(full, full[1:]))


def test_smoothing_does_not_cut_through_obstacle():
    path = [(0.5, 0.5), (1.5, 3.5), (2.5, 3.5), (3.5, 0.5)]
    assert len(smooth_path(path, make_grid(40, 40, WALL))) >= 3


@pytest.mark.parametrize("path, threshold, turns", [
    ([(0, 0), (1, 0), (2, 0)], 10.0, 0),
    ([(0, 0), (1, 0), (1, 1)], 10.0, 1),
    ([(0, 0), (1, 0), (2, 0.1)], 10.0, 0),
    ([(0, 0), (1, 0), (2, 0.1)], 5.0, 1),
    ([(0, 0), (1, 0), (1, 1), (0, 1)], 10.0, 2),
])
def test_count_turns(path, threshold, turns):
    assert count_turns(path, threshold) == turns
