"""Згладжування шляху - досліджуваний параметр варіанта 45.

За одну ітерацію ламана проходиться один раз: якщо вершини i та i+2 можна
з'єднати прямою без порушення відступу, вершина i+1 вилучається.
"""
import math

LIMITS = {"off": 0, "once": 1, "full": 1000}


def drop_collinear(points):
    """Вилучає вершини, у яких напрямок не змінюється."""
    if len(points) < 3:
        return list(points)
    result = [points[0]]
    for current, following in zip(points[1:], points[2:]):
        if abs(turn_angle(result[-1], current, following)) > 1e-6:
            result.append(current)
    return result + [points[-1]]


def merge_pairs(points, is_clear):
    """Одна ітерація згладжування."""
    result, index = [points[0]], 0
    while index < len(points) - 1:
        skip = index + 2 < len(points) and is_clear(points[index], points[index + 2])
        index += 2 if skip else 1
        result.append(points[index])
    return result


def smooth(points, is_clear, mode="full"):
    """Повертає (шлях, кількість виконаних ітерацій)."""
    if mode not in LIMITS:
        raise ValueError(f"невідомий режим згладжування: {mode}")
    if mode == "off" or len(points) < 3:
        return list(points), 0
    current = drop_collinear(points)
    for iteration in range(1, LIMITS[mode] + 1):
        shorter = drop_collinear(merge_pairs(current, is_clear))
        if len(shorter) == len(current):
            return current, iteration
        current = shorter
    return current, LIMITS[mode]


def turn_angle(a, b, c):
    """Кут повороту у вершині b, рад."""
    angle = math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])
    return math.atan2(math.sin(angle), math.cos(angle))


def count_turns(points):
    return sum(abs(turn_angle(*triple)) > 1e-6
               for triple in zip(points, points[1:], points[2:]))


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
