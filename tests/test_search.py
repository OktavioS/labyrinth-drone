import math

import pytest

from labyrinth_drone.domain.search import ALGORITHMS, count_moves

DIJKSTRA = ALGORITHMS["D"]


def board(*rows):
    passable = [[c != "#" for c in row] for row in rows]
    return passable, [[1.0] * len(rows[0]) for _ in rows]


def test_diagonal_costs_root_of_two():
    result = DIJKSTRA(*board("...", "...", "..."), (0, 0), (2, 2))
    assert result.cells == [(0, 0), (1, 1), (2, 2)]
    assert result.cost == pytest.approx(2 * math.sqrt(2))


def test_corner_is_not_cut():
    result = DIJKSTRA(*board(".#", ".."), (0, 0), (1, 1))
    assert result.cells == [(0, 0), (1, 0), (1, 1)]


def test_gap_between_two_diagonal_walls_is_closed():
    assert not DIJKSTRA(*board(".#", "#."), (0, 0), (1, 1)).found


def test_blocked_goal_and_start():
    passable, price = board(".#")
    assert not DIJKSTRA(passable, price, (0, 0), (0, 1)).found
    assert not DIJKSTRA(passable, price, (0, 1), (0, 0)).found


def test_start_equals_goal():
    result = DIJKSTRA(*board(".."), (0, 0), (0, 0))
    assert result.cells == [(0, 0)] and result.expanded == 1


def test_expensive_cells_are_avoided():
    passable, price = board(".....", ".....", ".....")
    for col in (1, 2, 3):
        price[0][col] = 5.0
    assert (0, 2) not in DIJKSTRA(passable, price, (0, 0), (0, 4)).cells


def test_dijkstra_expands_more_than_a_star_with_four_neighbours():
    field = board(*["." * 20] * 20)
    wide, narrow = (ALGORITHMS[c](*field, (10, 2), (10, 17)) for c in "DA")
    assert wide.cost == narrow.cost == 15
    assert wide.expanded > narrow.expanded


def test_count_moves():
    assert count_moves([(0, 0), (0, 1), (1, 2), (2, 2)]) == (2, 1)
    assert count_moves([]) == (0, 0)
