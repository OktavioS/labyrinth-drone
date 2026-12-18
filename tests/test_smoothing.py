import math

import pytest

from labyrinth_drone.domain.smoothing import (count_turns, drop_collinear, length, merge_pairs,
                                              smooth)

ARC = [(math.cos(a / 10), math.sin(a / 10)) for a in range(17)]


def always(a, b):
    return True


def never(a, b):
    return False


def test_collinear_points_are_dropped():
    assert drop_collinear([(0, 0), (1, 0), (2, 0), (2, 1)]) == [(0, 0), (2, 0), (2, 1)]
    assert drop_collinear([(0, 0)]) == [(0, 0)]


def test_one_iteration_halves_the_vertices():
    assert len(merge_pairs(ARC, always)) == 9


def test_modes_differ():
    lengths = {mode: len(smooth(ARC, always, mode)[0]) for mode in ("off", "once", "full")}
    assert lengths == {"off": 17, "once": 9, "full": 2}


def test_blocked_shortcuts_keep_the_path():
    points, iterations = smooth(ARC, never, "full")
    assert points == ARC and iterations == 1


def test_smoothing_never_makes_path_longer():
    assert length(smooth(ARC, always, "full")[0]) < length(ARC)


def test_unknown_mode():
    with pytest.raises(ValueError):
        smooth(ARC, always, "twice")


def test_count_turns():
    assert count_turns([(0, 0), (1, 0), (2, 0), (2, 1), (3, 1)]) == 2
