from glob import glob

from setuptools import find_packages, setup

package_name = "delivery_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/fonts", glob("fonts/*")),
        ("share/" + package_name + "/web", glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "mission_node = delivery_mission.mission_node:main",
        "pharmacy_node = delivery_mission.pharmacy_node:main",
        "qr_scanner_node = delivery_mission.qr_scanner_node:main",
        "guidance_node = delivery_mission.guidance_node:main",
        "robot_screen_node = delivery_mission.robot_screen_node:main",
        "demo_markers_node = delivery_mission.demo_markers_node:main",
    ]},
)
