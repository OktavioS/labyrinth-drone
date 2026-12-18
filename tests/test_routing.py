import math

import pytest

from labyrinth_drone.domain.grid import UNKNOWN, ClearanceMap
from labyrinth_drone.domain.routing import Router, RoutingConfig
from labyrinth_drone.domain.scenario import with_obstacle

START, GOAL = (-3.0, -3.0), (3.0, -3.0)


def test_path_goes_around_wall_with_clearance(frame, room):
    plan = Router().plan(frame, room, START, GOAL)
    assert plan.found and max(y for _, y in plan.points) > 2.5
    assert plan.points[0] == START and plan.points[-1] == GOAL
    assert ClearanceMap(frame, room).along(plan.points) >= 0.55
    assert plan.expanded > 0 and plan.time_ms > 0 and plan.diagonal > 0


def test_smoothing_reduces_length_and_turns(frame, room):
    plans = {mode: Router(RoutingConfig(smoothing=mode)).plan(frame, room, START, GOAL)
             for mode in ("off", "once", "full")}
    assert plans["full"].length < plans["off"].length
    assert plans["full"].turns <= plans["once"].turns <= plans["off"].turns
    assert plans["full"].expanded == plans["off"].expanded


def test_closed_passage_gives_no_path(frame, room):
    room[:, 98:102] = 100
    plan = Router().plan(frame, room, START, GOAL)
    assert not plan.found and plan.reason == "шляху немає"


def test_goal_near_wall_is_reached_by_short_approach(frame, room):
    goal = (-0.6, -2.0)            # до стіни 0,5 м, менше за відступ 0,6 м
    plan = Router().plan(frame, room, START, goal)
    assert plan.found and plan.points[-1] == goal


def test_goal_inside_wall_is_rejected(frame, room):
    assert Router().plan(frame, room, START, (0.0, -2.0)).reason == "ціль заблоковано"
    assert Router().plan(frame, room, (0.0, -2.0), GOAL).reason == "старт заблоковано"


def test_obstacle_changes_route(frame, room):
    router = Router()
    before = router.plan(frame, room, START, (-3.0, 3.0))
    blocked = with_obstacle(frame, room, (-3.0, 0.0), 0.2)
    after = router.plan(frame, blocked, START, (-3.0, 3.0))
    assert after.length > before.length
    assert min(math.dist(p, (-3.0, 0.0)) for p in after.points) > 0.75


def test_unknown_cells_are_allowed(frame, room):
    room[room == 0] = UNKNOWN
    assert Router().plan(frame, room, START, GOAL).found


def test_algorithm_can_be_replaced(frame, room):
    plan = Router(RoutingConfig(algorithm="A")).plan(frame, room, START, GOAL)
    assert plan.found and plan.diagonal == 0
    with pytest.raises(ValueError):
        Router(RoutingConfig(algorithm="Z"))
