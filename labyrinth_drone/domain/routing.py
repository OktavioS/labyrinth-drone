"""Побудова безпечного шляху в метрах: карта -> сітка пошуку -> згладжена ламана."""
import math
import time
from dataclasses import asdict, dataclass, field

import numpy as np

from .grid import UNKNOWN, ClearanceMap, GridFrame
from .search import ALGORITHMS, count_moves
from .smoothing import count_turns, length, smooth


@dataclass(frozen=True)
class RoutingConfig:
    algorithm: str = "D"
    smoothing: str = "full"
    clearance: float = 0.6        # безпечний відступ, м
    unknown_price: float = 2.0    # вартість кроку невідомою клітиною
    coarseness: int = 2           # клітина пошуку = coarseness клітин карти
    approach: float = 0.35        # найдовший підхід до точки, що стоїть ближче до стіни
    approach_clearance: float = 0.35


@dataclass
class Plan:
    points: list = field(default_factory=list)
    length: float = 0.0
    expanded: int = 0
    time_ms: float = 0.0
    straight: int = 0
    diagonal: int = 0
    turns: int = 0
    iterations: int = 0
    reason: str = ""

    @property
    def found(self):
        return bool(self.points)

    def stats(self):
        return {key: value for key, value in asdict(self).items() if key != "points"}


class Router:
    def __init__(self, config=RoutingConfig()):
        if config.algorithm not in ALGORITHMS:
            raise ValueError(f"невідомий алгоритм: {config.algorithm}")
        self.config = config

    def plan(self, frame, cells, start, goal):
        began = time.perf_counter()
        plan = self._build(frame, cells, tuple(start), tuple(goal))
        plan.time_ms = (time.perf_counter() - began) * 1000
        return plan

    def _build(self, frame, cells, start, goal):
        c = self.config
        clearance = ClearanceMap(frame, cells)
        coarse, passable, price = self._search_grid(frame, cells, clearance)
        first = self._anchor(coarse, passable, clearance, start)
        last = self._anchor(coarse, passable, clearance, goal)
        if first is None or last is None:
            return Plan(reason="старт заблоковано" if first is None else "ціль заблоковано")
        found = ALGORITHMS[c.algorithm](passable.tolist(), price.tolist(), first, last)
        if not found.found:
            return Plan(expanded=found.expanded, reason="шляху немає")
        corridor = [coarse.to_world(*cell) for cell in found.cells]
        smoothed, iterations = smooth(
            corridor, lambda a, b: clearance.along([a, b]) >= c.clearance, c.smoothing)
        points = _join(start, smoothed, goal)
        straight, diagonal = count_moves(found.cells)
        return Plan(points, length(points), found.expanded, 0.0, straight, diagonal,
                    count_turns(points), iterations)

    def _search_grid(self, frame, cells, clearance):
        """Розріджена сітка пошуку; відступ береться з детальної карти."""
        k = self.config.coarseness
        rows, cols = frame.shape[0] // k, frame.shape[1] // k
        coarse = GridFrame(frame.resolution * k, frame.origin, (rows, cols))
        row, col = np.mgrid[0:rows, 0:cols]
        x, y = coarse.to_world(row, col)
        passable = clearance.at(x, y) >= self.config.clearance
        unknown = cells[frame.to_cell(x, y)] == UNKNOWN
        return coarse, passable, np.where(unknown, self.config.unknown_price, 1.0)

    def _anchor(self, coarse, passable, clearance, point):
        """Найближча дозволена клітина, до якої з точки можна дійти прямою."""
        reach = self.config.approach
        row, col = (int(v) for v in coarse.to_cell(*point))
        span = int(math.ceil(reach / coarse.resolution))
        options = []
        for r in range(max(0, row - span), min(coarse.shape[0], row + span + 1)):
            for c in range(max(0, col - span), min(coarse.shape[1], col + span + 1)):
                gap = math.dist(point, coarse.to_world(r, c))
                if passable[r, c] and gap <= reach:
                    options.append((gap, (r, c)))
        here = float(clearance.at(*point))
        floor = self.config.approach_clearance
        if here < floor:
            return None
        for _, cell in sorted(options):
            if clearance.along([point, coarse.to_world(*cell)]) >= floor:
                return cell
        return None


def _join(start, middle, goal):
    """Додає точні кінці шляху замість центрів крайніх клітин, якщо ті поруч."""
    points = [start, *middle, goal]
    if len(points) > 3 and math.dist(points[0], points[1]) < 0.08:
        points.pop(1)
    if len(points) > 3 and math.dist(points[-1], points[-2]) < 0.08:
        points.pop(-2)
    return points
