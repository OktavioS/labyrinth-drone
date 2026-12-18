"""Реєстратор: журнал подій, траєкторія, карта й підсумкові показники."""
import csv
import json
from pathlib import Path as Folder

import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..domain.perception import nearest_range
from ..domain.report import FlightReport
from . import support

COLUMNS = ("t", "phase", "x", "y", "z", "true_x", "true_y", "vx", "vy", "nearest")


class Recorder(Node):
    def __init__(self):
        super().__init__("recorder")
        p = self.p = support.parameters(
            self, folder="results/flight", period=0.2, start_x=0.0, start_y=0.0, film=False,
            scenario="", algorithm="D", smoothing="full", clearance=0.6, max_speed=0.6,
            tolerance=0.2)
        self.folder = Folder(p["folder"])
        self.folder.mkdir(parents=True, exist_ok=True)
        self.report = FlightReport(
            {"scenario": Folder(p["scenario"]).stem,
             **{key: p[key] for key in ("algorithm", "smoothing", "clearance", "max_speed",
                                        "tolerance")}})
        self.rows, self.journal, self.frames, self.frame_times = [], [], [], []
        self.phase, self.leg = "PREFLIGHT", 1
        self.pose = self.true = self.grid = None
        self.velocity, self.nearest = (0.0, 0.0), float("inf")
        self.success, self.saved, self.done = False, False, False
        self.create_subscription(Odometry, "uav/odom", self.on_odometry, 20)
        self.create_subscription(Odometry, "truth/odom", self.on_truth, 10)
        self.create_subscription(Twist, "uav/velocity", self.on_velocity, 5)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "map", self.on_map, support.LATCHED)
        for topic, reader in (("mission/events", self.on_mission),
                              ("planner/stats", self.on_plan), ("scene/events", self.on_event)):
            self.create_subscription(String, topic, reader, support.JOURNAL)
        self.create_timer(p["period"], self.sample)

    @property
    def flying(self):
        return self.report.takeoff_at is not None and self.report.landed_at is None

    def on_odometry(self, message):
        point = message.pose.pose.position
        self.pose = (point.x, point.y, point.z)

    def on_truth(self, message):
        point = message.pose.pose.position
        self.true = (point.x - self.p["start_x"], point.y - self.p["start_y"])

    def on_velocity(self, message):
        self.velocity = (message.linear.x, message.linear.y)

    def on_scan(self, message):
        self.nearest = nearest_range(message.ranges, message.range_min)
        if self.flying and self.pose and self.pose[2] > 1.0:
            self.report.on_range(self.nearest)

    def on_map(self, message):
        self.grid = support.grid_parts(message)
        if self.p["film"] and self.flying:
            self.frames.append(self.grid[1])
            self.frame_times.append(support.now(self))

    def on_event(self, message):
        self.journal.append(json.loads(message.data))

    def on_plan(self, message):
        stats = json.loads(message.data)
        self.journal.append({"event": "plan", "leg": self.leg, **stats})
        self.report.on_plan(self.leg, stats)

    def on_mission(self, message):
        event = json.loads(message.data)
        self.journal.append(event)
        getattr(self, f"on_{event['event']}", lambda _: None)(event)

    def on_phase(self, event):
        self.phase, self.leg = event["to"], event["leg"]
        if self.phase == "DONE":
            self.save()

    def on_takeoff(self, event):
        self.report.takeoff_at = event["t"]

    def on_landed(self, event):
        self.report.landed_at, self.success = event["t"], True

    def on_abort(self, event):
        self.report.reason = event["reason"]

    def on_blocked(self, event):
        self.report.blocked += 1

    def on_checkpoint(self, event):
        true_error = None if self.true is None else float(
            np.hypot(*np.subtract(self.true, event["target"])))
        self.report.on_checkpoint(event["error"], true_error)

    def sample(self):
        if not self.flying or self.pose is None:
            return
        self.report.on_position(self.pose[:2], self.true)
        self.rows.append((support.now(self), self.phase, *self.pose, *(self.true or ("", "")),
                          *self.velocity, self.nearest))

    def save(self):
        """Записує журнал один раз - після завершення місії або за Ctrl+C."""
        if self.saved:
            return
        self.saved = self.done = True
        with open(self.folder / "track.csv", "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            writer.writerows([[round(v, 3) if isinstance(v, float) else v for v in row]
                              for row in self.rows])
        with open(self.folder / "events.jsonl", "w", encoding="utf-8") as stream:
            for event in sorted(self.journal, key=lambda item: item["t"]):
                stream.write(json.dumps(event, ensure_ascii=False) + "\n")
        summary = self.report.summary(self.success)
        (self.folder / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        if self.grid:
            frame, cells = self.grid
            np.savez_compressed(self.folder / "map.npz", cells=cells, origin=frame.origin,
                                resolution=frame.resolution)
        if self.frames:
            np.savez_compressed(self.folder / "film.npz", frames=np.array(self.frames),
                                times=self.frame_times)
        self.get_logger().info(f"журнал записано: {self.folder}")

    def close(self):
        self.save()


def main(args=None):
    support.spin(Recorder, args)
