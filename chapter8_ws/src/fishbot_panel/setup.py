import os
from glob import glob

from setuptools import find_packages, setup

package_name = "fishbot_panel"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "web"), glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="fishbot",
    maintainer_email="fishbot@todo.todo",
    description="FishBot 参数调优 Web 面板：实时修改 Nav2 规划器/速度参数并作用到 RViz + Gazebo",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "tui = fishbot_panel.tui:main",
            "panel = fishbot_panel.panel_node:main",
        ],
    },
)
