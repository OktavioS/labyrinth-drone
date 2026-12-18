import math

import numpy as np

from labyrinth_drone.domain.grid import (FREE, OCCUPIED, UNKNOWN, ClearanceMap, GridFrame,
                                         ScanMap, resample)

ANGLES = np.linspace(-math.pi, math.pi, 360, endpoint=False)


def test_world_to_cell_uses_floor():
    frame = GridFrame(0.5, (-1.0, -2.0), (8, 8))
    assert frame.to_cell(-0.01, -2.0) == (0, 1)
    assert frame.to_world(0, 1) == (-0.25, -1.75)


def test_negative_coordinates_are_outside():
    frame = GridFrame(0.5, (0.0, 0.0), (4, 4))
    assert not frame.contains(*frame.to_cell(-0.1, 0.1))


def test_scan_marks_hit_free_and_unknown(frame):
    grid = ScanMap(frame)
    for _ in range(3):
        grid.integrate((0, 0, 0), np.full(360, 2.0), ANGLES, 8.0)
    cells = grid.occupancy()
    assert cells[frame.to_cell(2.0, 0.01)] == OCCUPIED
    assert cells[frame.to_cell(1.0, 0.01)] == FREE
    assert cells[frame.to_cell(3.0, 0.01)] == UNKNOWN


def test_new_obstacle_appears_in_free_space(frame):
    grid = ScanMap(frame)
    for _ in range(50):
        grid.integrate((0, 0, 0), np.full(360, 4.0), ANGLES, 8.0)
    needed = 0
    while grid.occupancy()[frame.to_cell(1.5, 0.01)] != OCCUPIED:
        grid.integrate((0, 0, 0), np.full(360, 1.5), ANGLES, 8.0)
        needed += 1
    assert needed <= 5


def test_infinite_range_creates_no_obstacle(frame):
    grid = ScanMap(frame)
    grid.integrate((0, 0, 0), np.full(360, np.inf), ANGLES, 3.0)
    assert not (grid.occupancy() == OCCUPIED).any()
    assert grid.occupancy()[frame.to_cell(2.0, 0.01)] == FREE


def test_clearance_is_distance_to_wall(frame, room):
    clearance = ClearanceMap(frame, room)
    assert abs(clearance.at(-1.1, -1.0) - 1.0) < 0.06
    assert clearance.at(50.0, 0.0) == 0.0
    assert clearance.along([(-1, 0), (1, 0)]) == 0.0


def test_empty_map_has_no_limits(frame):
    assert math.isinf(ClearanceMap(frame, np.zeros(frame.shape, np.int8)).at(0, 0))


def test_resample_keeps_ends():
    points = resample([(0, 0), (1, 0), (1, 1)], 0.3)
    assert tuple(points[0]) == (0, 0) and tuple(points[-1]) == (1, 1)
    assert np.hypot(*np.diff(points, axis=0).T).max() <= 0.3
