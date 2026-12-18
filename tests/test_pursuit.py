import math

import numpy as np

from labyrinth_drone.domain.pursuit import Pursuit, PursuitConfig


def fly(pursuit, position, steps, dt=0.05):
    track, speeds = [np.array(position, float)], []
    for _ in range(steps):
        v = np.array(pursuit.command(track[-1], dt))
        speeds.append(np.hypot(*v))
        track.append(track[-1] + v * dt)
    return np.array(track), np.array(speeds)


def test_reaches_the_end_and_respects_limit():
    pursuit = Pursuit(PursuitConfig(max_speed=0.6))
    pursuit.follow([(0, 0), (3, 0), (3, 2)])
    track, speeds = fly(pursuit, (0, 0), 400)
    assert np.hypot(*(track - (3, 2)).T).min() < 0.07
    assert speeds.max() <= 0.6 + 1e-9


def test_slows_down_before_the_goal():
    pursuit = Pursuit()
    pursuit.follow([(0, 0), (3, 0)])
    track, speeds = fly(pursuit, (0, 0), 400)
    near = np.hypot(*(track[:-1] - (3, 0)).T) < 0.3
    assert speeds[near].min() < 0.25 < speeds.max()


def test_turn_is_slower_than_straight():
    straight, corner = Pursuit(), Pursuit()
    straight.follow([(0, 0), (4, 0)])
    corner.follow([(0, 0), (0.6, 0), (0.6, 4)])
    assert fly(corner, (0, 0), 40)[1][-1] < fly(straight, (0, 0), 40)[1][-1]


def test_acceleration_is_limited():
    pursuit = Pursuit(PursuitConfig(acceleration=0.5))
    pursuit.follow([(0, 0), (5, 0)])
    assert math.hypot(*pursuit.command((0, 0), 0.1)) <= 0.05 + 1e-9


def test_halt_and_empty_path():
    pursuit = Pursuit()
    assert pursuit.command((0, 0), 0.1) == (0.0, 0.0)
    pursuit.follow([(0, 0), (1, 0)])
    pursuit.command((0, 0), 0.5)
    assert pursuit.halt() == (0.0, 0.0)


def test_remaining_moves_forward_only():
    pursuit = Pursuit()
    pursuit.follow([(0, 0), (2, 0)])
    assert len(pursuit.remaining((0.9, 0.0), 0.5)) == 11
    assert pursuit.remaining((0.0, 0.0))[0][0] > 0.8
