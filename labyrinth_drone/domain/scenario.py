"""Маршрути, сценарії перешкод і правила вибору місця для них."""
import math

import numpy as np
import yaml

from .grid import OCCUPIED, ClearanceMap, resample


def load_targets(path, origin=(0.0, 0.0)):
    """Цілі за формулами (3), (4): координата старту мінус заданий зсув."""
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    offsets = data.get("offsets") or []
    if len(offsets) < 4:
        raise ValueError("маршрут має містити щонайменше чотири точки")
    return [(origin[0] - float(dx), origin[1] - float(dy)) for dx, dy in offsets]


def load_scenario(path):
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    return {"radius": float(data.get("radius", 0.2)),
            "static": [tuple(map(float, p)) for p in data.get("static") or []],
            "dynamic": data.get("dynamic")}


def with_obstacle(frame, cells, centre, radius):
    """Копія карти з уявною круглою перешкодою."""
    row, col = np.mgrid[0:frame.shape[0], 0:frame.shape[1]]
    x, y = frame.to_world(row, col)
    copy = cells.copy()
    copy[np.hypot(x - centre[0], y - centre[1]) <= radius] = OCCUPIED
    return copy


def placement_error(frame, cells, centre, radius, drone, targets, keep_off=1.0):
    """Чому тут не можна ставити перешкоду; порожній рядок - можна."""
    if ClearanceMap(frame, cells).at(*centre) < radius + 0.1:
        return "перетинає стіну"
    if math.dist(centre, drone) < radius + keep_off:
        return "занадто близько до дрона"
    if any(math.dist(centre, target) < radius + keep_off for target in targets):
        return "занадто близько до контрольної точки"
    return ""


def choose_spot(frame, cells, path, drone, targets, radius, ahead, can_bypass, random):
    """Випадкова точка запланованого шляху, яку дрон зможе обійти, або None."""
    samples = resample(path, 0.1)
    steps = np.hypot(*np.diff(samples, axis=0).T)
    walked = np.concatenate([[0.0], np.cumsum(steps)])
    options = [tuple(map(float, p)) for p, s in zip(samples, walked) if ahead[0] <= s <= ahead[1]]
    random.shuffle(options)
    for point in options:
        if not placement_error(frame, cells, point, radius, drone, targets) \
                and can_bypass(with_obstacle(frame, cells, point, radius)):
            return point
    return None
