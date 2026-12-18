import pytest

from labyrinth_drone.domain.mission import Mission, MissionConfig, Phase, View

TARGETS = [(1.0, 0.0), (1.0, 1.0)]


class Flight:
    """Проста модель дрона: виконує команди автомата без симулятора."""

    def __init__(self, **config):
        self.mission = Mission(TARGETS, MissionConfig(**config))
        self.view = View(t=0.0)
        self.events, self.path_exists = [], True
        self.commands = []

    def run(self, seconds, **changes):
        for name, value in changes.items():
            setattr(self.view, name, value)
        for _ in range(int(seconds / 0.1)):
            self.step()
        return self

    def step(self):
        v = self.view
        order = self.mission.tick(v)
        self.events += order.events
        if order.command:
            self.commands.append(order.command)
            self.obey(order.command)
        if order.plan_to:
            self.mission.offer_path([v.position, order.plan_to] if self.path_exists else [])
        v.position = tuple(p + s * 0.1 for p, s in zip(v.position, order.velocity))
        v.speed = sum(s * s for s in order.velocity) ** 0.5
        v.t += 0.1

    def obey(self, command):
        v = self.view
        if command == "guided":
            v.mode = "GUIDED"
        elif command == "arm":
            v.armed = True
        elif command == "takeoff":
            v.altitude = 1.6
        elif command == "land":
            v.mode, v.armed, v.altitude = "LAND", False, 0.0

    def names(self):
        return [event["event"] for event in self.events]

    def reason(self):
        return next(e["reason"] for e in self.events if e["event"] == "abort")


def test_full_mission():
    flight = Flight().run(60)
    assert flight.mission.success and flight.mission.phase is Phase.DONE
    assert flight.names().count("checkpoint") == 2
    assert max(flight.mission.errors) <= 0.2
    assert flight.commands == ["guided", "arm", "takeoff", "land"]


def test_waits_until_system_is_ready():
    flight = Flight().run(5, missing=["LiDAR"])
    assert flight.mission.phase is Phase.PREFLIGHT and not flight.commands


def test_preflight_timeout_names_missing_data():
    flight = Flight(preflight_timeout=2.0).run(4, missing=["карта"])
    assert "карта" in flight.reason() and not flight.mission.success


def test_blocked_path_stops_and_replans():
    flight = Flight().run(4)
    assert flight.mission.phase is Phase.CRUISE
    flight.run(0.1, blocked="LiDAR")
    assert flight.mission.phase is Phase.BLOCKED and flight.view.speed == 0
    flight.run(60, blocked="")
    assert flight.mission.success and "blocked" in flight.names()


def test_no_path_ends_with_landing():
    flight = Flight(planning_timeout=3.0)
    flight.path_exists = False
    flight.run(15)
    assert "PLANNING" in flight.reason()
    assert flight.commands[-1] == "land" and not flight.mission.success


@pytest.mark.parametrize("change, expected", [
    ({"stale": ["LiDAR"]}, "немає даних"),
    ({"nearest": 0.1}, "критична відстань"),
    ({"armed": False}, "двигуни"),
])
def test_dangerous_states_abort(change, expected):
    flight = Flight().run(4).run(1, **change)
    assert expected in flight.reason() and not flight.mission.success


@pytest.mark.parametrize("limit, expected", [
    ("mission_timeout", "час місії"), ("leg_timeout", "час ділянки")])
def test_time_limits(limit, expected):
    assert expected in Flight(**{limit: 2.0}).run(10).reason()


def test_missed_checkpoint_is_repeated():
    flight = Flight().run(4)
    while flight.mission.phase is not Phase.CHECKPOINT:
        flight.step()
    flight.view.position = (0.5, 0.0)
    flight.run(60)
    assert "missed" in flight.names() and flight.mission.success


def test_empty_route_is_rejected():
    with pytest.raises(ValueError):
        Mission([])
