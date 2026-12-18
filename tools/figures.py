#!/usr/bin/env python3
"""Рисунки й таблиці за журналами: python3 tools/figures.py results docs"""
import csv
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from flightdata import FlightData  # noqa: E402

from labyrinth_drone.domain.grid import ClearanceMap, GridFrame  # noqa: E402
from labyrinth_drone.domain.routing import Router, RoutingConfig  # noqa: E402

MODES = {"off": "вимкнене", "once": "одна ітерація", "full": "до припинення змін"}
COLOURS = {"off": "#b5541c", "once": "#7a5195", "full": "#00798c"}
MAP_COLOURS = ListedColormap(["#d9d9d9", "#ffffff", "#333333"])
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False})


def draw_map(axes, flight):
    layers = np.digitize(flight.cells, [-0.5, 50])
    axes.imshow(layers, cmap=MAP_COLOURS, vmin=0, vmax=2, origin="lower", extent=flight.extent)
    axes.set(xlabel="x, м", ylabel="y, м", aspect="equal", xlim=(-10.5, 10.5), ylim=(-10.5, 10.5))


def draw_targets(axes, flight):
    axes.plot(0, 0, "s", color="#2f7d32", ms=9, label="старт", zorder=6)
    for number, (x, y) in enumerate(flight.targets, 1):
        axes.plot(x, y, "o", color="white", mec="#c62828", mew=2, ms=13, zorder=6)
        axes.text(x, y, number, ha="center", va="center", fontsize=8, zorder=7)


def draw_obstacles(axes, flight):
    for item in flight.select("obstacle"):
        colour = "#f29d1f" if item["kind"] == "static" else "#9c27b0"
        name = "статична перешкода" if item["kind"] == "static" else "динамічна перешкода"
        axes.add_patch(plt.Circle((item["x"], item["y"]), item["radius"] + 0.08, color=colour,
                                  zorder=5, label=name))


def route_figure(flight, file):
    figure, axes = plt.subplots(figsize=(8, 7.6))
    draw_map(axes, flight)
    for index, plan in enumerate(p for p in flight.select("plan") if p["points"]):
        axes.plot(*np.array(plan["points"]).T, "--", color="#f9a825", lw=1.2,
                  label="побудовані шляхи" if index == 0 else None)
    axes.plot(flight.column("x"), flight.column("y"), color="#00798c", lw=2, label="політ")
    stops = [item["position"] for item in flight.select("blocked")]
    if stops:
        axes.plot(*np.array(stops).T, "x", color="#c62828", ms=8, mew=2, zorder=6,
                  label="зупинки й перебудови")
    draw_obstacles(axes, flight)
    draw_targets(axes, flight)
    axes.legend(loc="lower right", fontsize=9, framealpha=0.95)
    save(figure, file)


def timeline_figure(flight, file):
    t = flight.column("t") - flight.column("t")[0]
    speed = np.hypot(flight.column("vx"), flight.column("vy"))
    figure, (top, bottom) = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True)
    top.plot(t, speed, color="#00798c", lw=1.2)
    top.axhline(flight.summary["max_speed"], color="#888", ls=":", lw=1)
    top.set_ylabel("задана швидкість, м/с")
    near = flight.column("nearest")
    near[flight.column("z") < 1.0] = np.nan
    bottom.plot(t, near, color="#b5541c", lw=1.2)
    bottom.axhline(0.28, color="#c62828", ls=":", lw=1)
    bottom.text(t[-1], 0.3, "критична 0,28 м", ha="right", va="bottom", color="#c62828", fontsize=9)
    bottom.set(xlabel="час від зльоту, с", ylabel="найближча перешкода, м", ylim=(0, None))
    for axes in (top, bottom):
        for item in flight.select("checkpoint"):
            axes.axvline(item["t"] - flight.column("t")[0], color="#2f7d32", lw=0.8, alpha=0.6)
        for item in flight.select("obstacle"):
            if item["kind"] == "dynamic":
                axes.axvline(item["t"] - flight.column("t")[0], color="#9c27b0", lw=1.4)
    save(figure, file)


def study_figure(summaries, file):
    panels = (("planned_length_m", "Довжина маршруту, м"), ("duration_s", "Час місії, с"),
              ("turns", "Повороти"), ("min_distance_m", "Мінімальна відстань, м"))
    figure, axes = plt.subplots(1, 4, figsize=(12, 3.6))
    for ax, (key, title) in zip(axes, panels):
        values = [summaries[mode][key] for mode in MODES]
        bars = ax.bar(range(3), values, color=[COLOURS[m] for m in MODES], width=0.62)
        ax.bar_label(bars, [f"{v:.2f}".replace(".", ",") if key == "min_distance_m" else
                            f"{v:.0f}" if key == "turns" else f"{v:.1f}".replace(".", ",")
                            for v in values])
        ax.set_title(title, fontsize=11)
        ax.set_xticks(range(3), ["вимк.", "одна", "до кінця"])
        ax.margins(y=0.15)
        ax.tick_params(left=False, labelleft=False)
        ax.spines["left"].set_visible(False)
    save(figure, file)


def replan_on_known_map(flight):
    """Ті самі ділянки на готовій карті: відмінності дає лише згладжування."""
    frame = GridFrame(flight.resolution, tuple(flight.origin), flight.cells.shape)
    points = [(0.0, 0.0), *map(tuple, flight.targets)]
    clearance, result = ClearanceMap(frame, flight.cells), {}
    for mode in MODES:
        router = Router(RoutingConfig(smoothing=mode, clearance=flight.summary["clearance"]))
        plans = [router.plan(frame, flight.cells, a, b) for a, b in zip(points, points[1:])]
        result[mode] = {
            "plans": plans, "length": sum(p.length for p in plans),
            "turns": sum(p.turns for p in plans), "expanded": sum(p.expanded for p in plans),
            "straight": sum(p.straight for p in plans), "diagonal": sum(p.diagonal for p in plans),
            "time_ms": sum(p.time_ms for p in plans),
            "iterations": max(p.iterations for p in plans),
            "clearance": min(clearance.along(p.points) for p in plans)}
    return result


def smoothing_figure(flight, known, file):
    figure, axes = plt.subplots(1, 3, figsize=(12, 4.6), sharey=True)
    for ax, (mode, name) in zip(axes, MODES.items()):
        draw_map(ax, flight)
        path = np.array(known[mode]["plans"][0].points)
        ax.plot(*path.T, "-o", color=COLOURS[mode], lw=1.6, ms=3)
        ax.set(title=f"{name}: {known[mode]['plans'][0].turns} поворотів",
               xlim=(-7.5, 2.5), ylim=(-2.5, 10.2))
    save(figure, file)


def save(figure, file):
    figure.tight_layout()
    figure.savefig(file, dpi=170)
    plt.close(figure)
    print(file)


def main(results, output):
    output.mkdir(exist_ok=True)
    flights = {folder.name: FlightData(folder) for folder in sorted(results.iterdir())
               if (folder / "summary.json").exists()}
    for name, flight in flights.items():
        route_figure(flight, output / f"route_{name}.png")
        timeline_figure(flight, output / f"timeline_{name}.png")
    with open(output / "flights.csv", "w", newline="", encoding="utf-8-sig") as stream:
        keys = list(next(iter(flights.values())).summary)
        writer = csv.writer(stream, delimiter=";")
        writer.writerow(["flight", *keys])
        for name, flight in flights.items():
            writer.writerow([name, *(flight.summary[key] for key in keys)])
    study = {m: flights[f"smooth_{m}"] for m in MODES if f"smooth_{m}" in flights}
    if len(study) == 3:
        study_figure({mode: flight.summary for mode, flight in study.items()}, output / "study.png")
        known = replan_on_known_map(study["full"])
        smoothing_figure(study["full"], known, output / "smoothing.png")
        with open(output / "known_map.csv", "w", newline="", encoding="utf-8-sig") as stream:
            writer = csv.writer(stream, delimiter=";")
            writer.writerow(["smoothing", *[k for k in known["off"] if k != "plans"]])
            for mode, row in known.items():
                writer.writerow([mode, *[v for k, v in row.items() if k != "plans"]])


if __name__ == "__main__":
    main(Path(sys.argv[1] if len(sys.argv) > 1 else "results"),
         Path(sys.argv[2] if len(sys.argv) > 2 else "docs"))
