"""Сценарій перешкод: статичні до зльоту та динамічна під час польоту."""
import json
import math
import random
import subprocess

from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

from ..domain.grid import resample
from ..domain.routing import Router, RoutingConfig
from ..domain.scenario import choose_spot, load_scenario, load_targets, placement_error
from . import support

HEIGHT = 3.0
COLOURS = {"static": "0.95 0.6 0.1 1", "dynamic": "0.6 0.1 0.8 1"}
COLUMN = """<sdf version="1.9"><model name="{name}"><static>true</static><link name="body">
<collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder>
</geometry></collision><visual name="v"><geometry><cylinder><radius>{r}</radius>
<length>{h}</length></cylinder></geometry><material><ambient>{rgba}</ambient>
<diffuse>{rgba}</diffuse></material></visual></link></model></sdf>"""


class Scene(Node):
    def __init__(self):
        super().__init__("scene")
        p = self.p = support.parameters(
            self, scenario="", route="", world="maze", start_x=0.0, start_y=0.0, seed=0,
            dynamic_at="", clearance=0.6, algorithm="D")
        scenario = load_scenario(p["scenario"])
        self.radius, self.static = scenario["radius"], scenario["static"]
        self.dynamic = scenario["dynamic"]
        self.targets = load_targets(p["route"])
        # seed = 0 означає нове випадкове місце; використане зерно йде в журнал.
        self.seed = p["seed"] or random.SystemRandom().randrange(1, 10 ** 6)
        self.random = random.Random(self.seed)
        self.router = Router(RoutingConfig(clearance=p["clearance"], algorithm=p["algorithm"]))
        self.pose = self.grid = None
        self.path, self.leg, self.leg_start = [], 0, None
        self.event_pub = self.create_publisher(String, "scene/events", support.JOURNAL)
        self.ready_pub = self.create_publisher(String, "scene/ready", support.LATCHED)
        self.create_subscription(Odometry, "uav/odom", self.on_odometry, 20)
        self.create_subscription(OccupancyGrid, "map", self.on_map, support.LATCHED)
        self.create_subscription(Path, "planner/path", self.on_path, support.LATCHED)
        self.create_subscription(String, "mission/events", self.on_mission, support.JOURNAL)
        self.setup = self.create_timer(1.0, self.place_static)
        self.create_timer(0.5, self.place_dynamic)

    def on_odometry(self, message):
        position = message.pose.pose.position
        self.pose = (position.x, position.y)

    def on_map(self, message):
        self.grid = support.grid_parts(message)

    def on_path(self, message):
        self.path = support.path_points(message)

    def on_mission(self, message):
        event = json.loads(message.data)
        if event["event"] == "phase":
            self.leg = event["leg"] if event["to"] == "CRUISE" else 0
        elif event["event"] == "checkpoint":
            self.leg_start = self.pose

    def place_static(self):
        self.setup.cancel()
        for number, point in enumerate(self.static, 1):
            self.spawn("static", number, point)
        self.ready_pub.publish(String(data="ready"))

    def place_dynamic(self):
        """Перешкода виникає на шляху, коли дрон уже летить заданою ділянкою."""
        if not self.dynamic or self.leg != self.dynamic["leg"] or None in (self.pose, self.grid):
            return
        if math.dist(self.pose, self.leg_start or (0.0, 0.0)) < self.dynamic.get("after", 0.0):
            return
        point = self.requested() if self.p["dynamic_at"] else choose_spot(
            *self.grid, self.ahead(), self.pose, self.targets, self.radius,
            self.dynamic["ahead"], self.can_bypass, self.random)
        if point:
            self.dynamic = None
            self.spawn("dynamic", 1, point, drone=self.pose, seed=self.seed)

    def requested(self):
        """Координати, названі керівником: dynamic_at:="x,y" відносно старту."""
        point = tuple(float(v) for v in self.p["dynamic_at"].split(","))
        error = placement_error(*self.grid, point, self.radius, self.pose, self.targets)
        if error:
            self.get_logger().warning(f"перешкоду {point} відкладено: {error}",
                                      throttle_duration_sec=5.0)
        return None if error else point

    def ahead(self):
        """Решта шляху від вершини, найближчої до дрона."""
        samples = resample(self.path, 0.05)
        nearest = ((samples - self.pose) ** 2).sum(axis=1).argmin()
        return samples[nearest:]

    def can_bypass(self, cells):
        goal = self.targets[self.leg - 1]
        return self.router.plan(self.grid[0], cells, self.pose, goal).found

    def spawn(self, kind, number, point, **details):
        name = f"{kind}_{number}"
        model = COLUMN.format(name=name, r=self.radius, h=HEIGHT, rgba=COLOURS[kind])
        command = ["ros2", "run", "ros_gz_sim", "create", "-world", self.p["world"],
                   "-name", name, "-string", model, "-z", str(HEIGHT / 2),
                   "-x", f"{self.p['start_x'] + point[0]:.3f}",
                   "-y", f"{self.p['start_y'] + point[1]:.3f}"]
        try:
            outcome = subprocess.run(command, capture_output=True, text=True, timeout=30)
            created = outcome.returncode == 0
        except subprocess.TimeoutExpired:
            created = False
        event = {"t": support.now(self), "event": "obstacle", "kind": kind, "created": created,
                 "x": point[0], "y": point[1], "radius": self.radius, **details}
        self.event_pub.publish(support.text(event))
        self.get_logger().info(json.dumps(event, ensure_ascii=False))


def main(args=None):
    support.spin(Scene, args)
