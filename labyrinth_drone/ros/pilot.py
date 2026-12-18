"""Пілот: зводить дані для автомата місії та виконує його рішення."""
import json
import math
from dataclasses import fields

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.srv import GetPlan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from ..domain.grid import ClearanceMap
from ..domain.mission import AIRBORNE, Mission, MissionConfig, Phase, View
from ..domain.perception import gap_to_path, nearest_range, scan_points
from ..domain.pursuit import Pursuit, PursuitConfig
from ..domain.scenario import load_targets
from . import support


def defaults(config):
    return {item.name: item.default for item in fields(config)}


class Pilot(Node):
    def __init__(self):
        super().__init__("pilot")
        p = self.p = support.parameters(
            self, route="", rate=20.0, data_timeout=1.5, map_timeout=5.0, watch_ahead=2.0,
            blocked_clearance=0.32, **defaults(MissionConfig), **defaults(PursuitConfig))
        self.mission = Mission(
            load_targets(p["route"]),
            MissionConfig(**{key: p[key] for key in defaults(MissionConfig)}),
            Pursuit(PursuitConfig(**{key: p[key] for key in defaults(PursuitConfig)})))
        self.done = False
        self.seen = {}                 # назва даних -> час останнього отримання
        self.pose = (0.0, 0.0, 0.0)
        self.altitude = self.speed = 0.0
        self.scan = self.clearance = None
        self.autopilot = {"mode": "", "armed": False, "ready": False}
        self.scene_ready = False

        self.velocity_pub = self.create_publisher(Twist, "uav/velocity", 5)
        self.event_pub = self.create_publisher(String, "mission/events", support.JOURNAL)
        self.phase_pub = self.create_publisher(String, "mission/phase", support.LATCHED)
        self.create_subscription(Odometry, "uav/odom", self.on_odometry, 20)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "map", self.on_map, support.LATCHED)
        self.create_subscription(String, "autopilot/state", self.on_state, support.LATCHED)
        self.create_subscription(String, "scene/ready", self.on_scene, support.LATCHED)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.actions = {name: self.create_client(Trigger, f"autopilot/{name}")
                        for name in ("guided", "arm", "takeoff", "land")}
        self.planner = self.create_client(GetPlan, "plan_path")
        self.create_timer(1.0 / p["rate"], self.step)
        self.publish_event({"event": "route", "targets": self.mission.targets})

    # --- вхідні дані --------------------------------------------------------
    def mark(self, name):
        self.seen[name] = support.now(self)

    def on_odometry(self, message):
        position = message.pose.pose.position
        self.pose = (position.x, position.y, support.yaw_of(message.pose.pose.orientation))
        self.altitude = position.z
        self.speed = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        self.mark("одометрія")

    def on_scan(self, message):
        self.scan = message
        self.mark("LiDAR")

    def on_map(self, message):
        self.clearance = ClearanceMap(*support.grid_parts(message))
        self.mark("карта")

    def on_state(self, message):
        self.autopilot = json.loads(message.data)

    def on_scene(self, message):
        self.scene_ready = True

    # --- такт керування -----------------------------------------------------
    def step(self):
        order = self.mission.tick(self.view())
        for event in order.events:
            self.publish_event(event)
        if order.command:
            self.actions[order.command].call_async(Trigger.Request())
        if order.plan_to:
            self.request_plan(order.plan_to)
        if self.mission.phase in AIRBORNE:
            message = Twist()
            message.linear.x, message.linear.y = order.velocity
            self.velocity_pub.publish(message)
        self.done = self.mission.finished

    def view(self):
        return View(
            t=support.now(self), position=self.pose[:2], altitude=self.altitude,
            speed=self.speed, mode=self.autopilot["mode"], armed=self.autopilot["armed"],
            missing=self.missing() if self.mission.phase is Phase.PREFLIGHT else [],
            stale=self.stale(), blocked=self.blockage(),
            nearest=nearest_range(self.scan.ranges, self.scan.range_min)
            if self.scan else math.inf)

    def missing(self):
        """Чого ще немає для безпечного старту (вимоги FR-1, FR-3)."""
        lacking = [name for name in ("одометрія", "LiDAR", "карта") if name not in self.seen]
        lacking += [client.srv_name for client in (*self.actions.values(), self.planner)
                    if not client.service_is_ready()]
        if not self.tf_buffer.can_transform(support.MAP, support.LIDAR, Time()):
            lacking.append("TF map -> base_scan")
        if not self.autopilot["ready"]:
            lacking.append("готовність автопілота")
        if not self.scene_ready:
            lacking.append("сценарій перешкод")
        return lacking

    def stale(self):
        t = support.now(self)
        return [name for name, at in self.seen.items()
                if t - at > self.p["map_timeout" if name == "карта" else "data_timeout"]]

    def blockage(self):
        """Шлях непридатний, якщо його перекрито на карті або на свіжому скані."""
        pursuit = self.mission.pursuit
        if not pursuit.active or self.scan is None:
            return ""
        limit = self.p["blocked_clearance"]
        near = pursuit.remaining(self.pose[:2], self.p["watch_ahead"])
        hits = scan_points(self.pose, self.scan.ranges, support.scan_angles(self.scan),
                           self.scan.range_max)
        if gap_to_path(hits, near) < limit:
            return "LiDAR"
        if self.clearance and self.clearance.along(pursuit.remaining(self.pose[:2])) < limit:
            return "карта"
        return ""

    def request_plan(self, goal):
        request = GetPlan.Request()
        request.start = support.pose_message(self, *self.pose[:2])
        request.goal = support.pose_message(self, *goal)
        self.planner.call_async(request).add_done_callback(
            lambda future: self.mission.offer_path(support.path_points(future.result().plan)))

    def publish_event(self, event):
        event = {"t": support.now(self), "leg": self.mission.leg + 1, **event}
        self.event_pub.publish(support.text(event))
        self.phase_pub.publish(String(data=self.mission.phase.value))
        self.get_logger().info(json.dumps(event, ensure_ascii=False))


def main(args=None):
    support.spin(Pilot, args)
