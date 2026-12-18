from glob import glob

from setuptools import find_packages, setup

NAME = "labyrinth_drone"
NODES = ("autopilot", "mapper", "planner", "pilot", "scene", "recorder", "camera")

setup(
    name=NAME,
    version="1.0.0",
    packages=find_packages(include=[NAME, f"{NAME}.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{NAME}"]),
        (f"share/{NAME}", ["package.xml"]),
        (f"share/{NAME}/launch", glob("launch/*.py")),
        (f"share/{NAME}/config", glob("config/*.yaml") + glob("config/*.parm")),
        (f"share/{NAME}/config/routes", glob("config/routes/*.yaml")),
        (f"share/{NAME}/config/scenarios", glob("config/scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Денис Сковоронок",
    description="Автономний політ дрона лабіринтом",
    license="MIT",
    entry_points={"console_scripts": [f"{n} = {NAME}.ros.{n}:main" for n in NODES]},
)
