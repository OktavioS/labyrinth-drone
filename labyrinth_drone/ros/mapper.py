"""Картограф: карта зайнятості за сканами LiDAR і трансформаціями TF."""
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from ..domain.grid import ScanMap, square_frame
from . import support


class Mapper(Node):
    def __init__(self):
        super().__init__("mapper")
        self.p = support.parameters(
            self, size=23.0, resolution=0.05, max_range=8.0, publish_period=0.5,
            min_altitude=1.2, max_pose_age=0.5)
        self.frame = square_frame(self.p["size"], self.p["resolution"])
        self.map = ScanMap(self.frame)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", support.LATCHED)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(self.p["publish_period"], self.publish_map)

    def lidar_pose(self):
        """Поза LiDAR на карті (x, y, yaw) і висота або None, якщо дані застаріли."""
        try:
            found = self.tf_buffer.lookup_transform(support.MAP, support.LIDAR, Time())
        except TransformException:
            return None
        age = support.now(self) - Time.from_msg(found.header.stamp).nanoseconds * 1e-9
        if age > self.p["max_pose_age"]:
            return None
        shift = found.transform.translation
        return (shift.x, shift.y, support.yaw_of(found.transform.rotation)), shift.z

    def on_scan(self, scan):
        """Карта будується лише на робочій висоті, щоб не бачити землю при зльоті."""
        found = self.lidar_pose()
        if found is None or found[1] < self.p["min_altitude"]:
            return
        reach = min(self.p["max_range"], scan.range_max)
        self.map.integrate(found[0], scan.ranges, support.scan_angles(scan), reach)

    def publish_map(self):
        self.map_pub.publish(support.grid_message(self, self.frame, self.map.occupancy()))


def main(args=None):
    support.spin(Mapper, args)
