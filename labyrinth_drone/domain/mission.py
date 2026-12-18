"""Сценарій польоту як скінченний автомат без залежності від ROS.

Вузол щотакту передає знімок стану (View), автомат повертає рішення (Order).
"""
import math
from dataclasses import dataclass, field
from enum import Enum

from .pursuit import Pursuit


class Phase(str, Enum):
    PREFLIGHT = "PREFLIGHT"    # очікування тем, сервісів, TF і готовності автопілота
    GUIDED = "GUIDED"
    ARMING = "ARMING"
    CLIMB = "CLIMB"
    PLANNING = "PLANNING"
    CRUISE = "CRUISE"
    BLOCKED = "BLOCKED"
    CHECKPOINT = "CHECKPOINT"
    LANDING = "LANDING"
    ABORT = "ABORT"
    DONE = "DONE"


AIRBORNE = {Phase.PLANNING, Phase.CRUISE, Phase.BLOCKED, Phase.CHECKPOINT}


@dataclass(frozen=True)
class MissionConfig:
    altitude: float = 1.6
    tolerance: float = 0.20
    capture: float = 0.07          # ближче цього дрон зупиняється біля точки
    settle: float = 1.5            # пауза біля точки перед виміром похибки
    still_speed: float = 0.06
    look_time: float = 1.0         # пауза після зупинки, щоб карта оновилась
    retry: float = 1.0             # повтор команди автопілоту або запиту шляху
    answer_time: float = 8.0       # скільки чекати відповідь планувальника
    critical_distance: float = 0.28
    preflight_timeout: float = 240.0
    arming_timeout: float = 60.0
    climb_timeout: float = 40.0
    planning_timeout: float = 20.0
    leg_timeout: float = 240.0
    landing_timeout: float = 60.0
    mission_timeout: float = 900.0


@dataclass
class View:
    """Що система знає про політ у цей момент."""
    t: float
    position: tuple = (0.0, 0.0)
    altitude: float = 0.0
    speed: float = 0.0
    mode: str = ""
    armed: bool = False
    missing: list = field(default_factory=list)   # чого бракує для старту
    stale: list = field(default_factory=list)     # дані, що перестали надходити
    nearest: float = math.inf                     # найменша відстань LiDAR
    blocked: str = ""                             # чому шлях непридатний


@dataclass
class Order:
    velocity: tuple = (0.0, 0.0)
    command: str = ""              # guided, arm, takeoff, land
    plan_to: tuple = None          # запит шляху до точки
    events: list = field(default_factory=list)


class Mission:
    def __init__(self, targets, config=MissionConfig(), pursuit=None):
        if not targets:
            raise ValueError("маршрут порожній")
        self.targets = [tuple(t) for t in targets]
        self.config = config
        self.pursuit = pursuit or Pursuit()
        self.phase = Phase.PREFLIGHT
        self.leg = 0
        self.success = False
        self.errors = []
        self._since = self._last = None
        self._leg_since = self._takeoff_at = -math.inf
        self._asked = -math.inf
        self._answer = None
        self._still_since = None
        self._events = []
        self._handlers = {
            Phase.PREFLIGHT: self._preflight, Phase.GUIDED: self._guided,
            Phase.ARMING: self._arming, Phase.CLIMB: self._climb,
            Phase.PLANNING: self._planning, Phase.CRUISE: self._cruise,
            Phase.BLOCKED: self._blocked, Phase.CHECKPOINT: self._checkpoint,
            Phase.LANDING: self._landing, Phase.ABORT: self._abort,
            Phase.DONE: lambda *_: None}

    @property
    def target(self):
        return self.targets[min(self.leg, len(self.targets) - 1)]

    @property
    def finished(self):
        return self.phase is Phase.DONE

    def offer_path(self, points):
        """Відповідь планувальника; порожній список означає, що шляху немає."""
        if self.phase is Phase.PLANNING:
            self._answer = list(points)

    def tick(self, view):
        if self._since is None:
            self._since = self._last = view.t
        dt = min(0.5, max(0.0, view.t - self._last))
        self._last = view.t
        order = Order()
        problem = self._problem(view)
        if problem:
            self._fail(view, problem)
        self._handlers[self.phase](view, order, dt)
        order.events, self._events = self._events, []
        return order

    # --- переходи та загальні перевірки ------------------------------------
    def _go(self, phase, view, **details):
        self._note("phase", **{"from": self.phase.value, "to": phase.value}, **details)
        self.phase, self._since = phase, view.t
        self._asked, self._answer, self._still_since = -math.inf, None, None

    def _note(self, event, **details):
        self._events.append({"event": event, **details})

    def _fail(self, view, reason):
        self._note("abort", reason=reason)
        self.pursuit.clear()
        self._go(Phase.ABORT, view)

    def _problem(self, view):
        """Причина аварійного завершення або порожній рядок."""
        c = self.config
        if self.phase in AIRBORNE:
            if view.stale:
                return "немає даних: " + ", ".join(view.stale)
            if not view.armed:
                return "двигуни вимкнулись у польоті"
            if view.nearest < c.critical_distance:
                return f"критична відстань {view.nearest:.2f} м"
            if view.t - self._takeoff_at > c.mission_timeout:
                return "вичерпано час місії"
            if view.t - self._leg_since > c.leg_timeout:
                return "вичерпано час ділянки"
        limits = {Phase.PREFLIGHT: c.preflight_timeout, Phase.GUIDED: c.arming_timeout,
                  Phase.ARMING: c.arming_timeout, Phase.CLIMB: c.climb_timeout,
                  Phase.PLANNING: c.planning_timeout, Phase.LANDING: c.landing_timeout}
        if view.t - self._since > limits.get(self.phase, math.inf):
            missing = f" ({', '.join(view.missing)})" if view.missing else ""
            return f"тайм-аут стану {self.phase.value}{missing}"
        return ""

    def _repeat(self, view, order, command):
        """Повторює команду автопілоту, доки телеметрія не підтвердить її."""
        if view.t - self._asked >= self.config.retry:
            self._asked = view.t
            order.command = command

    def _is_still(self, view, duration):
        if view.speed > self.config.still_speed:
            self._still_since = None
        elif self._still_since is None:
            self._still_since = view.t
        return self._still_since is not None and view.t - self._still_since >= duration

    # --- стани --------------------------------------------------------------
    def _preflight(self, view, order, dt):
        if not view.missing:
            self._go(Phase.GUIDED, view)

    def _guided(self, view, order, dt):
        if view.mode == "GUIDED":
            self._go(Phase.ARMING, view)
        else:
            self._repeat(view, order, "guided")

    def _arming(self, view, order, dt):
        if view.armed:
            self._takeoff_at = view.t
            self._note("takeoff")
            self._go(Phase.CLIMB, view)
        else:
            self._repeat(view, order, "arm")

    def _climb(self, view, order, dt):
        if view.altitude >= 0.92 * self.config.altitude and self._is_still(view, 1.0):
            self._leg_since = view.t
            self._go(Phase.PLANNING, view)
        elif view.altitude < 0.3:
            self._repeat(view, order, "takeoff")

    def _planning(self, view, order, dt):
        """Дрон висить на місці, доки немає нового шляху."""
        if self._answer:
            self.pursuit.follow(self._answer)
            self._go(Phase.CRUISE, view, leg=self.leg + 1)
            return
        refused = self._answer is not None
        pause = self.config.retry if refused else self.config.answer_time
        if view.t - self._asked >= pause:
            self._asked, self._answer = view.t, None
            order.plan_to = self.target

    def _cruise(self, view, order, dt):
        if view.blocked:
            order.velocity = self.pursuit.halt()
            self.pursuit.clear()
            self._note("blocked", reason=view.blocked, position=view.position)
            self._go(Phase.BLOCKED, view)
        elif math.dist(view.position, self.target) <= self.config.capture:
            order.velocity = self.pursuit.halt()
            self.pursuit.clear()
            self._go(Phase.CHECKPOINT, view)
        else:
            order.velocity = self.pursuit.command(view.position, dt)

    def _blocked(self, view, order, dt):
        if self._is_still(view, self.config.look_time):
            self._go(Phase.PLANNING, view)

    def _checkpoint(self, view, order, dt):
        if not self._is_still(view, self.config.settle):
            return
        error = math.dist(view.position, self.target)
        if error > self.config.tolerance:
            self._note("missed", number=self.leg + 1, error=error)
            self._go(Phase.PLANNING, view)
            return
        self.errors.append(error)
        self.leg += 1
        self._note("checkpoint", number=self.leg, error=error, position=view.position,
                   target=self.targets[self.leg - 1])
        self._leg_since = view.t
        self._go(Phase.LANDING if self.leg == len(self.targets) else Phase.PLANNING, view)

    def _landing(self, view, order, dt):
        if not view.armed:
            self.success = True
            self._note("landed")
            self._go(Phase.DONE, view)
        elif view.mode != "LAND":
            self._repeat(view, order, "land")

    def _abort(self, view, order, dt):
        if not view.armed or view.t - self._since > self.config.landing_timeout:
            self._go(Phase.DONE, view)
        elif view.mode != "LAND":
            self._repeat(view, order, "land")
