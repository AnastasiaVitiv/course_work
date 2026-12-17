import os
from dataclasses import replace

import pytest
import yaml

from uav_nav.config import MissionConfig

PARAMS = os.path.join(os.path.dirname(__file__), "..", "config", "mission_params.yaml")


def load():
    with open(PARAMS, encoding="utf-8") as f:
        return MissionConfig(**yaml.safe_load(f)["mission_node"]["ros__parameters"])


def test_variant_29_parameters():
    cfg = load()
    cfg.validate()
    assert (cfg.heuristic_weight, cfg.allow_diagonal, cfg.smoothing_mode) == (1.5, True, "until_converged")
    assert (cfg.safety_margin, cfg.max_speed, cfg.goal_tolerance) == (0.7, 0.6, 0.2)
    assert len(cfg.waypoints) == 5 and cfg.waypoints[2] == (8.2, 0.5)


@pytest.mark.parametrize("changes", [
    {"safety_margin": 0.2},
    {"max_speed": 1.5},
    {"max_speed": 0.1},
    {"emergency_stop_distance": 0.9},
    {"waypoints_flat": [1.0, 2.0, 3.0]},
    {"waypoints_flat": [1.0, 2.0, 3.0, 4.0]},
])
def test_invalid_parameters_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(load(), **changes).validate()
