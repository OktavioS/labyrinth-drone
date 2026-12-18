#!/usr/bin/env python3
"""Відео польоту: ліворуч камера над дроном, праворуч карта, яку він будує.

python3 tools/film.py results/obstacles obstacles.mp4 "Назва польоту"
"""
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from flightdata import FlightData
from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT, MAP_SIZE = 1920, 1080, 780
LEFT = HEIGHT
PHASES = {"CLIMB": "Зліт", "PLANNING": "Планування шляху", "CRUISE": "Рух до точки",
          "BLOCKED": "Шлях перекрито: зупинка", "CHECKPOINT": "Точку досягнуто",
          "LANDING": "Автоматична посадка", "DONE": "Місію завершено", "ABORT": "Аварійна посадка",
          "GUIDED": "Режим GUIDED", "ARMING": "Увімкнення двигунів", "PREFLIGHT": "Перевірка систем"}
COLOURS = np.array([[58, 64, 72], [236, 239, 241], [20, 24, 28]], dtype=np.uint8)


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/{name}", size)


class Film:
    def __init__(self, folder, title):
        self.data, self.title = FlightData(folder), title
        saved = np.load(Path(folder) / "film.npz")
        self.maps, self.map_times = saved["frames"], saved["times"]
        self.times = np.loadtxt(Path(folder) / "camera.mp4.times")
        self.track_t = self.data.column("t")
        self.track = np.stack([self.data.column("x"), self.data.column("y")], axis=1)
        self.speed = np.hypot(self.data.column("vx"), self.data.column("vy"))
        self.near, self.z = self.data.column("nearest"), self.data.column("z")
        self.takeoff = self.data.select("takeoff")[0]["t"]
        self.fonts = {"title": font(30, True), "big": font(34, True), "text": font(24)}

    def pixel(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        size = self.data.cells.shape[0] * self.data.resolution
        x = LEFT + 30 + (points[:, 0] - self.data.origin[0]) / size * MAP_SIZE
        y = 90 + MAP_SIZE - (points[:, 1] - self.data.origin[1]) / size * MAP_SIZE
        return [tuple(p) for p in np.stack([x, y], axis=1)]

    def last(self, event, t):
        items = [item for item in self.data.select(event) if item["t"] <= t]
        return items[-1] if items else None

    def panel(self, canvas, t):
        draw = ImageDraw.Draw(canvas)
        index = int(np.searchsorted(self.map_times, t)) - 1
        if index >= 0:
            layers = COLOURS[np.digitize(self.maps[index], [-0.5, 50])][::-1]
            picture = cv2.resize(layers, (MAP_SIZE, MAP_SIZE), interpolation=cv2.INTER_AREA)
            canvas.paste(Image.fromarray(picture), (LEFT + 30, 90))
        draw.text((LEFT + 30, 32), self.title, fill="white", font=self.fonts["title"])
        phase = self.last("phase", t)
        phase = phase["to"] if phase else "PREFLIGHT"
        plan = self.last("plan", t)
        if plan and len(plan["points"]) > 1 and phase == "CRUISE":
            draw.line(self.pixel(plan["points"]), fill="#f29d1f", width=3)
        now = int(np.searchsorted(self.track_t, t))
        if now > 1:
            draw.line(self.pixel(self.track[:now]), fill="#0097a7", width=4)
        for item in self.data.select("obstacle"):
            if item["t"] <= t or item["kind"] == "static":
                x, y = self.pixel((item["x"], item["y"]))[0]
                colour = "#f29d1f" if item["kind"] == "static" else "#ab47bc"
                draw.ellipse([x - 10, y - 10, x + 10, y + 10], fill=colour)
        reached = sum(item["t"] <= t for item in self.data.select("checkpoint"))
        for number, (x, y) in enumerate(self.pixel(self.data.targets), 1):
            fill = "#43a047" if number <= reached else "#c62828"
            draw.ellipse([x - 13, y - 13, x + 13, y + 13], fill=fill, outline="white", width=2)
            draw.text((x, y), str(number), fill="white", font=font(16, True), anchor="mm")
        if 0 < now:
            x, y = self.pixel(self.track[min(now, len(self.track) - 1)])[0]
            draw.ellipse([x - 8, y - 8, x + 8, y + 8], fill="#00e5ff", outline="black", width=2)
        colour = {"BLOCKED": "#ff7043", "CHECKPOINT": "#66bb6a"}.get(phase, "white")
        draw.text((LEFT + 30, 888), PHASES.get(phase, phase), fill=colour, font=self.fonts["big"])
        k = min(max(now - 1, 0), len(self.speed) - 1)
        near = self.near[k] if self.z[k] > 1.0 else float("nan")
        blocked = sum(item["t"] <= t for item in self.data.select("blocked"))
        lines = (f"Час {max(0.0, t - self.takeoff):6.1f} с     швидкість {self.speed[k]:.2f} м/с",
                 f"Точки {reached}/{len(self.data.targets)}     зупинок через перешкоди {blocked}",
                 f"До найближчої перешкоди {near:.2f} м" if near == near else
                 "До найближчої перешкоди -")
        for row, line in enumerate(lines):
            draw.text((LEFT + 30, 944 + 40 * row), line.replace(".", ","), fill="#cfd8dc", font=self.fonts["text"])

    def render(self, file, speedup=1):
        start, stop = self.takeoff - 4, self.track_t[-1] + 4
        source = cv2.VideoCapture(str(self.data.folder / "camera.mp4"))
        encoder = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
             f"{WIDTH}x{HEIGHT}", "-r", str(10 * speedup), "-i", "-", "-c:v", "libx264", "-crf",
             "23", "-preset", "medium", "-pix_fmt", "yuv420p", "-r", "30", file],
            stdin=subprocess.PIPE)
        good, frame = source.read()
        position = 0
        for t in np.arange(max(start, self.times[0]), min(stop, self.times[-1]), 0.1):
            # Частина кадрів могла загубитися, тому беремо останній знятий до t.
            while position + 1 < len(self.times) and self.times[position + 1] <= t:
                good, following = source.read()
                frame = following if good else frame
                position += 1
            canvas = Image.new("RGB", (WIDTH, HEIGHT), "#171b20")
            canvas.paste(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)), (0, 0))
            self.panel(canvas, t)
            encoder.stdin.write(canvas.tobytes())
        encoder.stdin.close()
        encoder.wait()


if __name__ == "__main__":
    Film(sys.argv[1], sys.argv[3] if len(sys.argv) > 3 else "").render(sys.argv[2])
