"""Планувальник: сервіс plan_path відповідає шляхом за поточною картою."""
from nav_msgs.msg import OccupancyGrid, Path
from nav_msgs.srv import GetPlan
from rclpy.node import Node
from std_msgs.msg import String

from ..domain.routing import Plan, Router, RoutingConfig
from . import support


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        values = support.parameters(self, algorithm="D", smoothing="full", clearance=0.6,
                                    unknown_price=2.0, coarseness=2, approach=0.35,
                                    approach_clearance=0.35)
        self.router = Router(RoutingConfig(**values))
        self.grid = None
        self.path_pub = self.create_publisher(Path, "planner/path", support.LATCHED)
        self.stats_pub = self.create_publisher(String, "planner/stats", support.JOURNAL)
        self.create_subscription(OccupancyGrid, "map", self.on_map, support.LATCHED)
        self.create_service(GetPlan, "plan_path", self.on_request)

    def on_map(self, message):
        self.grid = support.grid_parts(message)

    def on_request(self, request, response):
        start, goal = (p.pose.position for p in (request.start, request.goal))
        plan = Plan(reason="немає карти") if self.grid is None else \
            self.router.plan(*self.grid, (start.x, start.y), (goal.x, goal.y))
        response.plan = support.path_message(self, plan.points)
        self.path_pub.publish(response.plan)
        self.stats_pub.publish(support.text({
            "t": support.now(self), "points": plan.points, **plan.stats()}))
        self.get_logger().info(
            f"шлях {plan.length:.1f} м, {plan.expanded} клітин, {plan.time_ms:.0f} мс"
            if plan.found else f"шлях не побудовано: {plan.reason}")
        return response


def main(args=None):
    support.spin(Planner, args)
