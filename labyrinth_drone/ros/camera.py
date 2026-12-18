"""Запис відео з камери, що летить над дроном (лише для демонстрації)."""
import subprocess

from rclpy.node import Node
from sensor_msgs.msg import Image

from . import support


class Camera(Node):
    def __init__(self):
        super().__init__("camera")
        self.p = support.parameters(self, file="flight.mp4", rate=10)
        self.encoder = None
        self.times = []
        self.create_subscription(Image, "camera", self.on_image, 20)

    def on_image(self, message):
        if self.encoder is None:
            self.encoder = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                 "-s", f"{message.width}x{message.height}", "-r", str(self.p["rate"]), "-i", "-",
                 "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
                 self.p["file"]], stdin=subprocess.PIPE, start_new_session=True)
        self.encoder.stdin.write(bytes(message.data))
        self.times.append(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)

    def close(self):
        if self.encoder:
            self.encoder.stdin.close()
            self.encoder.wait()
            with open(self.p["file"] + ".times", "w", encoding="utf-8") as stream:
                stream.write("\n".join(f"{t:.3f}" for t in self.times))


def main(args=None):
    support.spin(Camera, args)
