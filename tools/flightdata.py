"""Читання журналу одного польоту."""
import csv
import json
from pathlib import Path

import numpy as np


class FlightData:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.summary = json.loads((self.folder / "summary.json").read_text(encoding="utf-8"))
        with open(self.folder / "events.jsonl", encoding="utf-8") as stream:
            self.events = [json.loads(line) for line in stream]
        with open(self.folder / "track.csv", encoding="utf-8") as stream:
            self.track = list(csv.DictReader(stream))
        saved = np.load(self.folder / "map.npz")
        self.cells, self.origin = saved["cells"], saved["origin"]
        self.resolution = float(saved["resolution"])

    def column(self, name):
        return np.array([float(row[name]) for row in self.track])

    def select(self, event):
        return [item for item in self.events if item["event"] == event]

    @property
    def targets(self):
        return self.select("route")[0]["targets"]

    @property
    def extent(self):
        rows, cols = self.cells.shape
        return (self.origin[0], self.origin[0] + cols * self.resolution,
                self.origin[1], self.origin[1] + rows * self.resolution)
