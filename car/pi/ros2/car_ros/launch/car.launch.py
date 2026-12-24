"""Start the whole car:  ros2 launch car_ros car.launch.py task:=1   (or task:=2)

Options: speed:=400 (ticks/s, at most 600), port:=/dev/ttyUSB0, web:=8080,
         image:=<picture> (bench test without the camera), fixed_calibration:=true,
         camera:=false (bench test: another program publishes /lane/measurement)
Then:    ros2 run car_ros command start      (and ... command stop)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    task = LaunchConfiguration("task")
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in (
        ("task", "1"), ("speed", "400.0"), ("port", "/dev/ttyUSB0"), ("web", "8080"),
        ("image", ""), ("fixed_calibration", "false"), ("camera", "true"), ("console", "false"))]
    lanes = PythonExpression(["2 if ", task, " == 2 else 1"])
    nodes = [
        Node(package="car_ros", executable="robot_driver", output="screen",
             parameters=[{"port": LaunchConfiguration("port")}]),
        Node(package="car_ros", executable="lane_detection", output="screen",
             condition=IfCondition(LaunchConfiguration("camera")),
             parameters=[{"web": LaunchConfiguration("web"), "image": LaunchConfiguration("image"),
                          "fixed_calibration": LaunchConfiguration("fixed_calibration")}]),
        Node(package="car_ros", executable="obstacle_detection", output="screen",
             condition=IfCondition(PythonExpression([task, " == 2"]))),
        Node(package="car_ros", executable="localization", output="screen",
             parameters=[{"lanes": lanes}]),
        Node(package="car_ros", executable="motion_controller", output="screen",
             parameters=[{"task": task, "speed": LaunchConfiguration("speed"),
                          "console": LaunchConfiguration("console")}]),
    ]
    return LaunchDescription(args + nodes)
