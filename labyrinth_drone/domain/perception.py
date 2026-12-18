"""Перевірки за поточним сканом LiDAR, які не чекають оновлення карти."""
import numpy as np


def scan_points(pose, ranges, angles, max_range):
    """Точки влучань у системі координат карти."""
    ranges = np.asarray(ranges, dtype=float)
    good = np.isfinite(ranges) & (ranges < max_range)
    heading = np.asarray(angles)[good] + pose[2]
    return np.stack([pose[0] + ranges[good] * np.cos(heading),
                     pose[1] + ranges[good] * np.sin(heading)], axis=1)


def nearest_range(ranges, minimum):
    """Найменше коректне значення скана, м."""
    ranges = np.asarray(ranges, dtype=float)
    good = ranges[np.isfinite(ranges) & (ranges > minimum)]
    return float(good.min()) if len(good) else float("inf")


def gap_to_path(points, path):
    """Найменша відстань між точками скана і ділянкою шляху."""
    if not len(points) or not len(path):
        return float("inf")
    difference = points[:, None, :] - np.asarray(path)[None, :, :]
    return float(np.sqrt((difference ** 2).sum(axis=2)).min())
