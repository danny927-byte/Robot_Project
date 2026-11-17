from glob import glob

from setuptools import find_packages, setup

package_name = "target_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "approach_planner_node = target_navigation.approach_planner_node:main",
    ]},
)
