import pytest

from uav_nav.mission_manager import MissionManager, position_error

WAYPOINTS = [(5.14, -0.16), (5.84, 2.16), (8.2, 0.5), (5.85, -0.60), (5.3, -1.0)]


def test_targets_follow_formulas_3_and_4():
    m = MissionManager(WAYPOINTS, 0.2)
    targets = m.set_home(1.0, 2.0)
    assert targets[0] == pytest.approx((1.0 - 5.14, 2.0 + 0.16))
    assert targets[2] == pytest.approx((1.0 - 8.2, 2.0 - 0.5))


def test_position_error_formula_8():
    assert position_error((1.0, 1.0), (4.0, 5.0)) == pytest.approx(5.0)


def test_reach_check_at_tolerance_boundary():
    m = MissionManager(WAYPOINTS, 0.2)
    tx, ty = m.set_home(0.0, 0.0)[0]
    assert m.is_reached((tx + 0.2 - 1e-9, ty))
    assert not m.is_reached((tx + 0.21, ty))
    assert m.is_reached((tx + 0.1, ty + 0.1))
    assert not m.is_reached((tx + 0.15, ty + 0.15))


def test_waypoints_are_completed_in_order_with_errors():
    m = MissionManager(WAYPOINTS, 0.2)
    targets = m.set_home(0.0, 0.0)
    errors = []
    for i, (tx, ty) in enumerate(targets):
        assert m.number == i + 1 and not m.is_complete()
        errors.append(m.complete_current((tx + 0.1, ty)))
    assert m.is_complete()
    assert errors == pytest.approx([0.1] * 5)
