"""Один політ: Gazebo + ArduPilot SITL + вузли системи."""
import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from labyrinth_drone.model import build_model

ARGUMENTS = {
    "name": ("flight", "назва польоту, підкаталог у results"),
    "results": ("results", "каталог журналів"),
    "route": ("r03", "файл із config/routes"),
    "scenario": ("clear", "файл із config/scenarios"),
    "smoothing": ("full", "згладжування: off, once, full"),
    "algorithm": ("D", "алгоритм планування: D або A"),
    "clearance": ("0.6", "безпечний відступ, м"),
    "max_speed": ("0.6", "гранична швидкість, м/с"),
    "tolerance": ("0.2", "допуск контрольної точки, м"),
    "seed": ("0", "зерно випадкового місця перешкоди; 0 - щоразу нове"),
    "dynamic_at": ("", "координати динамічної перешкоди x,y замість випадкових"),
    "start_x": ("0.0", "старт дрона у світі, м"),
    "start_y": ("0.0", "старт дрона у світі, м"),
    "instance": ("0", "номер SITL, якщо порти зайняті іншою симуляцією"),
    "video": ("false", "записати відео камери"),
    "gui": ("false", "показати вікно Gazebo"),
}
NUMBERS = ("clearance", "max_speed", "tolerance", "start_x", "start_y")


def prepare(context):
    a = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    a.update({name: float(a[name]) for name in NUMBERS})
    instance, video = int(a["instance"]), a["video"] == "true"
    here = Path(get_package_share_directory("labyrinth_drone"))
    folder = Path(a["results"]).resolve() / a["name"]
    folder.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="labyrinth_"))     # eeprom і журнали SITL

    models = Path(get_package_share_directory("ardupilot_gz_description")) / "models"
    model = work / "drone.sdf"
    model.write_text(build_model((models / "iris_with_lidar" / "model.sdf").read_text(),
                                 (models / "lidar_2d" / "model.sdf").read_text(),
                                 instance, video))
    world = Path(get_package_share_directory("ardupilot_gz_gazebo")) / "worlds" / "maze.sdf"
    sitl = Path(get_package_prefix("ardupilot_sitl"))
    defaults = sitl / "share" / "ardupilot_sitl" / "config" / "default_params"

    route = str(here / "config" / "routes" / f"{a['route']}.yaml")
    scenario = str(here / "config" / "scenarios" / f"{a['scenario']}.yaml")
    start = {"start_x": a["start_x"], "start_y": a["start_y"]}
    plan = {key: a[key] for key in ("algorithm", "clearance")}
    limits = {key: a[key] for key in ("max_speed", "tolerance")}

    def stop(name):
        """Без цих процесів політ неможливий, тому їх збій зупиняє весь запуск."""
        return Shutdown(reason=f"завершився процес {name}")

    def node(executable, vital=False, **overrides):
        return Node(package="labyrinth_drone", executable=executable, output="screen",
                    on_exit=stop(executable) if vital else None,
                    parameters=[str(here / "config" / "drone.yaml"),
                                {"use_sim_time": True, **overrides}])

    recorder = node("recorder", folder=str(folder), scenario=scenario, film=video,
                    smoothing=a["smoothing"], **plan, **limits, **start)
    actions = [
        ExecuteProcess(cmd=["gz", "sim", "-r", "-v1", *([] if a["gui"] == "true" else ["-s"]),
                            str(world)], name="gazebo", on_exit=stop("gazebo")),
        Node(package="ros_gz_sim", executable="create", arguments=[
            "-world", "maze", "-name", "iris", "-file", str(model), "-z", "0.2",
            "-x", str(a["start_x"]), "-y", str(a["start_y"])]),
        ExecuteProcess(cmd=[str(sitl / "bin" / "arducopter"), "--model", "JSON",
                            "--instance", str(instance), "--sim-address", "127.0.0.1",
                            "--defaults", ",".join(map(str, (
                                defaults / "copter.parm", defaults / "gazebo-iris.parm",
                                here / "config" / "sitl.parm")))],
                       cwd=str(work), name="arducopter", on_exit=stop("arducopter")),
        Node(package="ros_gz_bridge", executable="parameter_bridge", parameters=[
            {"config_file": str(here / "config" / "bridge.yaml")}]),
        # Gazebo видає час 1000 разів на секунду; вузлам вистачає сотні.
        Node(package="topic_tools", executable="throttle",
             arguments=["messages", "clock_gazebo", "100.0", "clock"]),
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
            "--z", "0.075", "--frame-id", "base_link", "--child-frame-id", "base_scan"]),
        node("autopilot", vital=True, url=f"tcp:127.0.0.1:{5760 + 10 * instance}"),
        node("mapper", vital=True),
        node("planner", vital=True, smoothing=a["smoothing"], **plan),
        node("pilot", route=route, **limits),
        node("scene", route=route, scenario=scenario, seed=int(a["seed"]),
             dynamic_at=a["dynamic_at"], **plan, **start),
        recorder,
        RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=[
            Shutdown(reason="журнал записано")])),
    ]
    if video:
        actions += [
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge",
                 arguments=["/camera@sensor_msgs/msg/Image[gz.msgs.Image"]),
            node("camera", file=str(folder / "camera.mp4"))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value, description=about)
          for name, (value, about) in ARGUMENTS.items()),
        # Окремий розділ Gazebo не змішує цю симуляцію з іншими на тому ж комп'ютері.
        SetEnvironmentVariable("GZ_PARTITION", f"labyrinth_{os.getpid()}"),
        OpaqueFunction(function=prepare),
    ])
