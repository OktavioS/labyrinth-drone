"""Карта зайнятості: накопичення сканів LiDAR і запити про вільний простір."""
from dataclasses import dataclass

import cv2
import numpy as np

UNKNOWN, FREE, OCCUPIED = -1, 0, 100


@dataclass(frozen=True)
class GridFrame:
    """Прив'язка сітки до світу: розмір клітини, кут карти і кількість клітин."""
    resolution: float
    origin: tuple
    shape: tuple          # (рядки, стовпці)

    def to_cell(self, x, y):
        """Формули (5), (6) методичних вказівок; працює і для масивів."""
        col = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return row, col

    def to_world(self, row, col):
        """Центр клітини в метрах."""
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def contains(self, row, col):
        return (row >= 0) & (col >= 0) & (row < self.shape[0]) & (col < self.shape[1])


def square_frame(size, resolution):
    """Квадратна карта зі стороною size, у центрі якої стоїть точка старту.

    Сітку зсунуто на пів клітини: грані стін стоять на круглих координатах, і на
    межі двох клітин найменша похибка розкидала б стіну по обох.
    """
    cells = int(round(size / resolution))
    corner = -size / 2 - resolution / 2
    return GridFrame(resolution, (corner, corner), (cells, cells))


class ScanMap:
    """Карта в логарифмах шансів, яку доповнює кожен скан."""

    def __init__(self, frame, hit=0.9, miss=0.4, limit=2.5, threshold=0.6):
        self.frame = frame
        self.hit, self.miss = hit, miss
        self.limit, self.threshold = limit, threshold
        self.odds = np.zeros(frame.shape, dtype=np.float32)
        self.seen = np.zeros(frame.shape, dtype=bool)

    def integrate(self, pose, ranges, angles, max_range):
        """Промінь звільняє клітини на своєму шляху і займає клітину влучання."""
        x, y, yaw = pose
        ranges = np.asarray(ranges, dtype=float)
        hit = np.isfinite(ranges) & (ranges < max_range)
        length = np.where(hit, ranges, max_range)
        cos, sin = np.cos(angles + yaw), np.sin(angles + yaw)
        along = np.arange(0.0, max_range, self.frame.resolution / 2)[None, :]
        inside = along < (length - self.frame.resolution)[:, None]
        free = self._mask(x + along * cos[:, None], y + along * sin[:, None], inside)
        occupied = self._mask(x + length * cos, y + length * sin, hit)
        free &= ~occupied
        self.odds[free] -= self.miss
        self.odds[occupied] += self.hit
        np.clip(self.odds, -self.limit, self.limit, out=self.odds)
        self.seen |= free | occupied

    def _mask(self, xs, ys, valid):
        row, col = self.frame.to_cell(xs, ys)
        valid = valid & self.frame.contains(row, col)
        mask = np.zeros(self.frame.shape, dtype=bool)
        mask[row[valid], col[valid]] = True
        return mask

    def occupancy(self):
        """Значення nav_msgs/OccupancyGrid: -1, 0 або 100."""
        cells = np.where(self.odds > self.threshold, OCCUPIED, FREE).astype(np.int8)
        cells[~self.seen] = UNKNOWN
        return cells


class ClearanceMap:
    """Відстань від кожної точки карти до найближчої зайнятої клітини."""

    def __init__(self, frame, cells):
        self.frame, self.cells = frame, cells
        free = (cells != OCCUPIED).astype(np.uint8)
        if free.all():
            self.distance = np.full(frame.shape, np.inf, dtype=np.float32)
        else:
            steps = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
            self.distance = np.maximum(0.0, (steps - 0.5) * frame.resolution)

    def at(self, x, y):
        """Відстань до перешкоди в точках; за межами карти - нуль."""
        row, col = self.frame.to_cell(x, y)
        inside = self.frame.contains(row, col)
        found = self.distance[np.where(inside, row, 0), np.where(inside, col, 0)]
        return np.where(inside, found, 0.0)

    def along(self, points):
        """Найменша відстань до перешкод уздовж ламаної."""
        samples = resample(points, self.frame.resolution)
        return float(self.at(samples[:, 0], samples[:, 1]).min())


def resample(points, step):
    """Точки ламаної з кроком не більшим за step."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    pieces = [points[:1]]
    for a, b in zip(points, points[1:]):
        count = max(1, int(np.ceil(np.hypot(*(b - a)) / step)))
        pieces.append(a + (b - a) * (np.arange(1, count + 1) / count)[:, None])
    return np.vstack(pieces)
