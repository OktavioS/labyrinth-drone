"""Підготовка опису дрона для Gazebo: 2D LiDAR, порт SITL і камера супроводу."""
import re

FOLLOW_CAMERA = """<sensor name="follow" type="camera"><pose>0 -1.8 6 0 1.28 1.5708</pose>
<topic>camera</topic><update_rate>10</update_rate><always_on>1</always_on>
<camera><horizontal_fov>1.15</horizontal_fov>
<image><width>1080</width><height>1080</height></image>
<clip><near>0.3</near><far>60</far></clip></camera></sensor>"""


def build_model(iris, lidar, instance=0, camera=False):
    """Повертає SDF моделі Iris з убудованою ланкою base_scan."""
    link = re.search(r'<link name="base_scan">.*</link>', lidar, re.S).group(0)
    extra = "<pose>0 0 0.075 0 0 0</pose>"
    link = link.replace('<link name="base_scan">', '<link name="base_scan">' + extra)
    if camera:
        link = link.replace("</link>", FOLLOW_CAMERA + "</link>")
    include = r'<include merge="true">\s*<uri>model://lidar_\dd</uri>.*?</include>'
    model, replaced = re.subn(include, lambda _: link, iris, flags=re.S)
    if replaced != 1:
        raise ValueError("у моделі дрона не знайдено LiDAR")
    port = 9002 + 10 * instance
    return re.sub(r"<fdm_port_in>\d+</fdm_port_in>", f"<fdm_port_in>{port}</fdm_port_in>", model)
