"""Показники польоту з таблиці 7 методичних вказівок."""
import math


class FlightReport:
    def __init__(self, settings):
        self.settings = dict(settings)
        self.errors, self.true_errors = [], []
        self.travelled = 0.0
        self.nearest = math.inf
        self.localization = 0.0
        self.takeoff_at = self.landed_at = None
        self.reason = ""
        self.blocked = 0
        self._legs = {}           # ділянка -> перелік прийнятих шляхів
        self._last = None

    def on_position(self, estimated, true=None):
        """Відстань рахується за одометрією симулятора, якщо вона доступна."""
        point = true or estimated
        if self._last is not None:
            self.travelled += math.dist(point, self._last)
        self._last = point
        if true is not None:
            self.localization = max(self.localization, math.dist(estimated, true))

    def on_range(self, value):
        self.nearest = min(self.nearest, value)

    def on_plan(self, leg, stats):
        if not stats["reason"]:
            self._legs.setdefault(leg, []).append({**stats, "at": self.travelled})

    def on_checkpoint(self, error, true_error=None):
        self.errors.append(error)
        if true_error is not None:
            self.true_errors.append(true_error)

    def _planned(self):
        """Остаточний маршрут: пройдене до перебудови плюс останній шлях ділянки."""
        return sum(plans[-1]["at"] - plans[0]["at"] + plans[-1]["length"]
                   for plans in self._legs.values())

    def summary(self, success):
        plans = [plan for leg in self._legs.values() for plan in leg]
        duration = None
        if self.takeoff_at is not None and self.landed_at is not None:
            duration = self.landed_at - self.takeoff_at

        def total(key):
            return sum(plan[key] for plan in plans)

        return {
            **self.settings, "success": success, "reason": self.reason,
            "duration_s": duration,
            "planned_length_m": self._planned(), "travelled_m": self.travelled,
            "plans": len(plans), "replans": len(plans) - len(self._legs),
            "stops": self.blocked,
            "planning_ms_total": total("time_ms"),
            "planning_ms_mean": total("time_ms") / len(plans) if plans else None,
            "expanded_total": total("expanded"),
            "straight_moves": total("straight"), "diagonal_moves": total("diagonal"),
            "turns": total("turns"),
            "min_distance_m": self.nearest if math.isfinite(self.nearest) else None,
            "checkpoint_errors_m": self.errors,
            "checkpoint_true_errors_m": self.true_errors,
            "max_localization_error_m": self.localization,
        }
