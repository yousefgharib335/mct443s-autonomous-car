from glob import glob
from setuptools import setup

setup(
    name="car_ros",
    version="1.0.0",
    packages=["car_ros"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/car_ros"]),
        ("share/car_ros", ["package.xml"]),
        ("share/car_ros/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "robot_driver = car_ros.robot_driver:main",
        "lane_detection = car_ros.lane_detection:main",
        "obstacle_detection = car_ros.obstacle_detection:main",
        "localization = car_ros.localization:main",
        "motion_controller = car_ros.motion_controller:main",
        "command = car_ros.command:main",
        "console = car_ros.console:main",
    ]},
)
