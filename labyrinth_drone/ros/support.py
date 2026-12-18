"""Спільне для вузлів: QoS, перетворення повідомлень, життєвий цикл."""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from ..domain.grid import GridFrame

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
JOURNAL = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAP, BASE, LIDAR = "map", "base_link", "base_scan"


def now(node):
    """Час симуляції, с."""
    return node.get_clock().now().nanoseconds * 1e-9


def parameters(node, **defaults):
    """Оголошує параметри вузла і повертає їх значення."""
    for name, value in defaults.items():
        node.declare_parameter(name, value)
    return {name: node.get_parameter(name).value for name in defaults}


def text(data):
    return String(data=json.dumps(data, ensure_ascii=False))


def stamp(node):
    return node.get_clock().now().to_msg()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def set_yaw(quaternion, yaw):
    quaternion.z, quaternion.w = math.sin(yaw / 2), math.cos(yaw / 2)


def pose_message(node, x, y):
    message = PoseStamped()
    message.header.frame_id, message.header.stamp = MAP, stamp(node)
    message.pose.position.x, message.pose.position.y = float(x), float(y)
    message.pose.orientation.w = 1.0
    return message


def transform(when, parent, child, x, y, z, yaw):
    message = TransformStamped()
    message.header.stamp, message.header.frame_id, message.child_frame_id = when, parent, child
    shift = message.transform.translation
    shift.x, shift.y, shift.z = float(x), float(y), float(z)
    set_yaw(message.transform.rotation, yaw)
    return message


def path_message(node, points):
    message = Path()
    message.header.frame_id, message.header.stamp = MAP, stamp(node)
    message.poses = [pose_message(node, x, y) for x, y in points]
    return message


def path_points(message):
    return [(p.pose.position.x, p.pose.position.y) for p in message.poses]


def grid_message(node, frame, cells):
    message = OccupancyGrid()
    message.header.frame_id, message.header.stamp = MAP, stamp(node)
    message.info.resolution = float(frame.resolution)
    message.info.height, message.info.width = frame.shape
    message.info.origin.position.x, message.info.origin.position.y = map(float, frame.origin)
    message.info.origin.orientation.w = 1.0
    message.data = cells.ravel().tolist()
    return message


def grid_parts(message):
    """OccupancyGrid -> (GridFrame, масив клітин)."""
    info = message.info
    frame = GridFrame(info.resolution, (info.origin.position.x, info.origin.position.y),
                      (info.height, info.width))
    return frame, np.array(message.data, dtype=np.int8).reshape(frame.shape)


def scan_angles(scan):
    return scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment


def spin(factory, args=None):
    """Працює до Ctrl+C або до прапорця done; потім викликає node.close()."""
    rclpy.init(args=args)
    node = factory()
    try:
        while rclpy.ok() and not getattr(node, "done", False):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node, "close"):
            node.close()
        node.destroy_node()
        rclpy.try_shutdown()
