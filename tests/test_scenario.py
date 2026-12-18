import math
import random

import numpy as np
import pytest

from labyrinth_drone.domain.perception import gap_to_path, nearest_range, scan_points
from labyrinth_drone.domain.scenario import (choose_spot, load_scenario, load_targets,
                                             placement_error)

PATH = [(-4.0, 0.0), (-4.0, 4.0)]


def test_targets_are_start_minus_offset(tmp_path):
    file = tmp_path / "route.yaml"
    file.write_text("offsets: [[4.6, 1.4], [6.2, 0.5], [8.2, -0.1], [6.4, -1.4]]")
    targets = load_targets(file, origin=(1.0, 0.0))
    assert targets[0] == pytest.approx((-3.6, -1.4))
    assert targets[2] == pytest.approx((-7.2, 0.1))


@pytest.mark.parametrize("content", ["", "offsets: [[1, 2]]"])
def test_short_route_is_rejected(tmp_path, content):
    file = tmp_path / "route.yaml"
    file.write_text(content)
    with pytest.raises(ValueError):
        load_targets(file)


def test_scenario_defaults(tmp_path):
    file = tmp_path / "scenario.yaml"
    file.write_text("static: [[1, 2]]")
    assert load_scenario(file) == {"radius": 0.2, "static": [(1.0, 2.0)], "dynamic": None}


@pytest.mark.parametrize("centre, expected", [
    ((0.0, 0.0), "стіну"), ((-3.0, -3.5), "дрона"), ((-3.0, 2.5), "точки"), ((-3.0, 0.0), "")])
def test_placement_rules(frame, room, centre, expected):
    error = placement_error(frame, room, centre, 0.2, (-3.0, -3.0), [(-3.0, 3.0)])
    assert expected in error and bool(expected) == bool(error)


def test_spot_is_on_path_ahead_of_drone(frame, room):
    path = [(-3.0, -3.0), (-3.0, 4.0)]
    point = choose_spot(frame, room, path, path[0], [path[1]], 0.2, (2.0, 4.0),
                        lambda cells: True, random.Random(1))
    assert point[0] == pytest.approx(-3.0) and 2.0 <= math.dist(point, path[0]) <= 4.0


def test_no_spot_when_bypass_is_impossible(frame, room):
    assert choose_spot(frame, room, PATH, PATH[0], [], 0.2, (1.5, 3.0),
                       lambda cells: False, random.Random(1)) is None


def test_lidar_checks():
    ranges, angles = [2.0, float("inf"), 0.01], np.array([math.pi / 2, 0.0, 1.0])
    hits = scan_points((1.0, 0.0, 0.0), ranges[:2], angles[:2], 8.0)
    assert hits[0] == pytest.approx((1.0, 2.0)) and len(hits) == 1
    assert nearest_range(ranges, 0.08) == 2.0
    assert gap_to_path(hits, [(1.0, 1.5)]) == pytest.approx(0.5)
    assert math.isinf(gap_to_path(hits, [])) and math.isinf(nearest_range([], 0.1))
