"""Рух уздовж ламаної за точкою, що біжить попереду дрона (pure pursuit)."""
import math
from dataclasses import dataclass

import numpy as np

from .grid import resample

STEP = 0.05


@dataclass(frozen=True)
class PursuitConfig:
    max_speed: float = 0.6
    min_speed: float = 0.12
    lookahead: float = 0.45
    brake_gain: float = 0.7       # швидкість на метр відстані до цілі, 1/с
    turn_speed: float = 0.25      # швидкість на повороті 90 градусів і більше
    acceleration: float = 0.5


class Pursuit:
    def __init__(self, config=PursuitConfig()):
        self.config = config
        self.velocity = np.zeros(2)
        self.clear()

    def clear(self):
        self.samples = np.empty((0, 2))
        self.index = 0

    def follow(self, points):
        self.samples = resample(points, STEP)
        self.index = 0

    @property
    def active(self):
        return len(self.samples) > 0

    def remaining(self, position, horizon=math.inf):
        """Ще не пройдена частина шляху не довша за horizon."""
        self._advance(position)
        count = len(self.samples) if math.isinf(horizon) else int(horizon / STEP) + 1
        return self.samples[self.index:self.index + count]

    def command(self, position, dt):
        """Швидкість (vx, vy) з обмеженням прискорення."""
        wanted = self._wanted(np.asarray(position, dtype=float)) if self.active else np.zeros(2)
        change = wanted - self.velocity
        limit = self.config.acceleration * dt
        size = np.hypot(*change)
        self.velocity = self.velocity + change * (limit / size if size > limit else 1.0)
        return float(self.velocity[0]), float(self.velocity[1])

    def halt(self):
        """Негайна нульова команда."""
        self.velocity = np.zeros(2)
        return 0.0, 0.0

    def _wanted(self, position):
        c = self.config
        self._advance(position)
        target = self._ahead(c.lookahead)
        offset = target - position
        distance = np.hypot(*offset)
        if distance < 1e-3:
            return np.zeros(2)
        rest = math.dist(position, target) + (
            len(self.samples) - 1 - self._index_ahead(c.lookahead)) * STEP
        speed = min(c.max_speed, c.brake_gain * rest, self._turn_limit(offset, target))
        return offset / distance * max(c.min_speed, speed)

    def _turn_limit(self, offset, target):
        """Чим різкіший поворот попереду, тим менша швидкість."""
        beyond = self._ahead(2.5 * self.config.lookahead) - target
        if np.hypot(*beyond) < 0.1:
            return self.config.max_speed
        angle = abs(math.atan2(offset[0] * beyond[1] - offset[1] * beyond[0], offset @ beyond))
        share = min(1.0, angle / (math.pi / 2))
        return self.config.max_speed - share * (self.config.max_speed - self.config.turn_speed)

    def _index_ahead(self, distance):
        return min(len(self.samples) - 1, self.index + int(round(distance / STEP)))

    def _ahead(self, distance):
        return self.samples[self._index_ahead(distance)]

    def _advance(self, position):
        """Найближча точка шляху в межах метра вперед: назад шлях не повертає."""
        window = self.samples[self.index:self.index + int(1.0 / STEP)]
        if len(window):
            self.index += int(np.argmin(np.hypot(*(window - np.asarray(position)).T)))
