"""Шлюз MAVLink <-> ROS 2: телеметрія EKF, команди швидкості та сервіси польоту."""
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from . import support

mav = mavutil.mavlink
GUIDED, LAND = 4, 9
MODES = {0: "STABILIZE", GUIDED: "GUIDED", 5: "LOITER", 6: "RTL", LAND: "LAND"}
STREAMS = {mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 30, mav.MAVLINK_MSG_ID_ATTITUDE: 30,
           mav.MAVLINK_MSG_ID_SYS_STATUS: 2, mav.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 2}
# Використовуються лише vx, vy, vz і курс; решту полів автопілот ігнорує.
VELOCITY_AND_YAW = 0b100111000111
EKF_READY = mav.ESTIMATOR_VELOCITY_HORIZ | mav.ESTIMATOR_POS_HORIZ_ABS


class Autopilot(Node):
    def __init__(self):
        super().__init__("autopilot")
        self.p = support.parameters(
            self, url="tcp:127.0.0.1:5760", altitude=1.6, climb_gain=0.8, climb_limit=0.5,
            command_timeout=1.0, ack_timeout=3.0)
        self.link = mavutil.mavlink_connection(self.p["url"], source_system=245, retries=60)
        self.armed, self.mode, self.ready, self.ekf = False, "", False, False
        self.yaw, self.hold_yaw, self.z = None, None, 0.0
        self.acks = {}
        self.velocity, self.velocity_at = (0.0, 0.0), None
        self.streaming = False

        self.odometry = self.create_publisher(Odometry, "uav/odom", 20)
        self.state = self.create_publisher(String, "autopilot/state", support.LATCHED)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "uav/velocity", self.on_velocity, 5)
        for name, action in (("guided", self.guided), ("arm", self.arm),
                             ("takeoff", self.takeoff), ("land", self.land)):
            self.create_service(Trigger, f"autopilot/{name}", self.handler(action))
        wall = support.rclpy.clock.Clock(clock_type=support.rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.01, self.pump, clock=wall)
        self.create_timer(0.05, self.send_velocity, clock=wall)
        self.create_timer(1.0, self.keep_alive, clock=wall)

    # --- телеметрія ---------------------------------------------------------
    def pump(self):
        while True:
            message = self.link.recv_match(blocking=False)
            if message is None:
                return
            reader = getattr(self, f"read_{message.get_type().lower()}", None)
            if reader and message.get_srcComponent() == mav.MAV_COMP_ID_AUTOPILOT1:
                reader(message)

    def read_heartbeat(self, message):
        self.armed = bool(message.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        self.mode = MODES.get(message.custom_mode, str(message.custom_mode))
        self.publish_state()

    def read_sys_status(self, message):
        self.ready = bool(message.onboard_control_sensors_health & mav.MAV_SYS_STATUS_PREARM_CHECK)

    def read_ekf_status_report(self, message):
        self.ekf = message.flags & EKF_READY == EKF_READY

    def read_attitude(self, message):
        self.yaw = message.yaw

    def read_command_ack(self, message):
        self.acks[message.command] = message.result

    def read_statustext(self, message):
        self.get_logger().info(f"автопілот: {message.text}")

    def read_local_position_ned(self, message):
        """NED автопілота -> ENU, прийнята в ROS: x на схід, y на північ, z вгору.

        Нуль EKF - точка, де дрон увімкнули, тому він збігається з початком карти.
        """
        if self.yaw is None:
            return
        self.z = -message.z
        yaw = math.pi / 2 - self.yaw
        odometry = Odometry()
        odometry.header.stamp = support.stamp(self)
        odometry.header.frame_id, odometry.child_frame_id = support.MAP, support.BASE
        position, speed = odometry.pose.pose.position, odometry.twist.twist.linear
        position.x, position.y, position.z = message.y, message.x, self.z
        speed.x, speed.y, speed.z = message.vy, message.vx, -message.vz
        support.set_yaw(odometry.pose.pose.orientation, yaw)
        self.odometry.publish(odometry)
        self.tf.sendTransform(support.transform(odometry.header.stamp, support.MAP, support.BASE,
                                                message.y, message.x, self.z, yaw))

    def publish_state(self):
        self.state.publish(support.text({"mode": self.mode, "armed": self.armed,
                                         "ready": self.ready and self.ekf}))

    # --- команди ------------------------------------------------------------
    def keep_alive(self):
        self.link.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER,
                                     mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if self.yaw is None:
            for message_id, rate in STREAMS.items():
                self.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, 1e6 / rate)

    def command(self, code, *values):
        values = list(values) + [0.0] * (7 - len(values))
        self.link.mav.command_long_send(self.link.target_system or 1, 1, code, 0, *values)

    def confirm(self, code, *values):
        """Надсилає команду і чекає COMMAND_ACK; повертає (успіх, пояснення)."""
        self.acks.pop(code, None)
        self.command(code, *values)
        deadline = time.monotonic() + self.p["ack_timeout"]
        while code not in self.acks and time.monotonic() < deadline:
            self.pump()
            time.sleep(0.005)
        result = self.acks.get(code)
        if result is None:
            return False, "немає відповіді автопілота"
        return result == mav.MAV_RESULT_ACCEPTED, mav.enums["MAV_RESULT"][result].name

    def handler(self, action):
        def respond(request, response):
            response.success, response.message = action()
            if not response.success:
                self.get_logger().warning(f"{action.__name__}: {response.message}")
            return response
        return respond

    def set_mode(self, mode):
        return self.confirm(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)

    def guided(self):
        return self.set_mode(GUIDED)

    def arm(self):
        self.hold_yaw = self.yaw
        return self.confirm(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def takeoff(self):
        return self.confirm(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, self.p["altitude"])

    def land(self):
        self.streaming = False
        return self.set_mode(LAND)

    def on_velocity(self, message):
        self.velocity = (message.linear.x, message.linear.y)
        self.velocity_at = time.monotonic()
        self.streaming = self.mode == "GUIDED" and self.armed

    def send_velocity(self):
        """Якщо команди від місії перестали надходити, дрон зупиняється."""
        if not self.streaming or self.mode != "GUIDED" or not self.armed:
            return
        fresh = time.monotonic() - self.velocity_at < self.p["command_timeout"]
        east, north = self.velocity if fresh else (0.0, 0.0)
        limit = self.p["climb_limit"]
        up = max(-limit, min(limit, self.p["climb_gain"] * (self.p["altitude"] - self.z)))
        self.link.mav.set_position_target_local_ned_send(
            0, self.link.target_system or 1, 1, mav.MAV_FRAME_LOCAL_NED, VELOCITY_AND_YAW,
            0, 0, 0, north, east, -up, 0, 0, 0, self.hold_yaw or 0.0, 0)

    def close(self):
        self.link.close()


def main(args=None):
    support.spin(Autopilot, args)
