import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def make_world(sim_share, description_share, output, start_y, start_yaw, task=1):
    urdf = ET.parse(description_share / 'urdf/car.urdf')
    robot = urdf.getroot()
    robot.extend(ET.parse(sim_share / 'config/task1_camera.xml').getroot())
    robot.find("joint[@name='camera_optical_joint']/parent").set('link', 'lane_camera_link')
    if task == 2:
        robot.extend(ET.parse(sim_share / 'config/task2_lidar.xml').getroot())
    description = ET.tostring(robot, encoding='unicode')
    prefix = 'package://mct443s_description/'
    for mesh in urdf.getroot().iter('mesh'):
        uri = mesh.attrib['filename']
        if not uri.startswith(prefix):
            raise ValueError(f'Unexpected car mesh URI: {uri}')
        path = description_share / uri[len(prefix):]
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set('filename', path.as_uri())
    urdf.getroot().extend(ET.parse(sim_share / 'config/gazebo.xml').getroot())
    model_path = output / 'car_sim.urdf'
    urdf.write(model_path, encoding='utf-8', xml_declaration=True)

    converted = subprocess.run(
        ['gz', 'sdf', '-p', str(model_path)], capture_output=True, text=True, check=True,
    )
    model = ET.fromstring(converted.stdout).find('model')
    if model is None:
        raise ValueError(f'SDFormat returned no car model: {converted.stderr.strip()}')
    expected_sensors = {'front_camera', 'imu'}
    if task == 2:
        expected_sensors.add('lane_lidar')
    missing = expected_sensors - {item.get('name') for item in model.iter('sensor')}
    if missing:
        raise ValueError(f'SDFormat dropped car sensors: {sorted(missing)}')
    if model.find('link[@name="base_footprint"]') is None:
        raise ValueError('SDFormat did not preserve base_footprint as a physical link')
    ET.SubElement(model, 'pose').text = f'0 {start_y} 0.006 0 0 {start_yaw}'
    world_file = 'two_lane.sdf' if task == 2 else 'black_tape.sdf'
    world = ET.parse(sim_share / 'worlds' / world_file)
    world.getroot().find('world').append(model)
    path = output / world_file
    world.write(path, encoding='utf-8', xml_declaration=True)
    return path, description


def wsl_gui_environment():
    # WSLg exposes X11. Qt's default Wayland backend can abort in RViz.
    if os.environ.get('WSL_DISTRO_NAME') and os.environ.get('DISPLAY'):
        return {'QT_QPA_PLATFORM': os.environ.get('QT_QPA_PLATFORM') or 'xcb'}
    return {}


def navigation_nodes(task, lane_share, start_y, start_yaw):
    enabled = IfCondition(LaunchConfiguration('lane_following'))
    speed = LaunchConfiguration('forward_speed')
    rows = {'row_start': 0.44, 'row_end': 0.55}
    if task == 1:
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lane_share / 'launch/lane_following.launch.py')),
            launch_arguments={
                'forward_speed': speed,
                **{key: str(value) for key, value in rows.items()},
                'course_length': '10.0',
                'finish_heading_distance': '0.85',
            }.items(),
            condition=enabled,
        )]
    return [
        Node(
            package='mct443s_navigation', executable='lane_detector', output='screen',
            parameters=[rows], condition=enabled,
        ),
        Node(
            package='mct443s_navigation', executable='obstacle_detector', output='screen',
            condition=enabled,
        ),
        Node(
            package='mct443s_navigation', executable='task2_controller', output='screen',
            parameters=[{
                'forward_speed': ParameterValue(speed, value_type=float),
                'start_y': start_y,
                'start_yaw': start_yaw,
            }],
            condition=enabled,
        ),
    ]


def start_simulation(context):
    sim_share = Path(get_package_share_directory('mct443s_simulation'))
    description_share = Path(get_package_share_directory('mct443s_description'))
    lane_share = Path(get_package_share_directory('mct443s_navigation'))
    task = int(LaunchConfiguration('task').perform(context))
    if task not in (1, 2):
        raise ValueError('task must be 1 or 2')
    start_y_arg = LaunchConfiguration('start_y').perform(context)
    start_y = (-0.2 if task == 2 else 0.0) if start_y_arg == 'auto' else float(start_y_arg)
    start_yaw = float(LaunchConfiguration('start_yaw').perform(context))
    if not all(math.isfinite(value) for value in (start_y, start_yaw)):
        raise ValueError('Start position and heading must be finite.')

    work = TemporaryDirectory(prefix='mct443s_gazebo_')
    path, description = make_world(sim_share, description_share, Path(work.name), start_y, start_yaw, task)
    bridge_config = sim_share / 'config/bridge.yaml'
    if task == 2:
        task2_config = Path(work.name) / 'bridge.yaml'
        task2_config.write_text(bridge_config.read_text() + '\n' +
                                (sim_share / 'config/task2_bridge.yaml').read_text())
        bridge_config = task2_config
    gui = IfCondition(LaunchConfiguration('gui')).evaluate(context)
    command = ['gz', 'sim', '-r', '-v', '3']
    if not gui:
        command.extend(['-s', '--headless-rendering'])
    gui_environment = wsl_gui_environment()
    simulator = ExecuteProcess(
        cmd=[*command, str(path)], name='gazebo', output='screen',
        additional_env=gui_environment if gui else None,
    )
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: work.cleanup(),
        )])),
        RegisterEventHandler(OnProcessExit(
            target_action=simulator,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo exited'))],
        )),
        LogInfo(msg=f'Generated Gazebo world: {path}'),
        simulator,
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='gazebo_bridge', output='screen',
            parameters=[{'config_file': str(bridge_config)}],
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    description, value_type=str,
                ),
                'use_sim_time': True,
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            additional_env=gui_environment,
            arguments=['-d', str(sim_share / 'config/car.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        *navigation_nodes(task, lane_share, start_y, start_yaw),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('lane_following', default_value='false'),
        DeclareLaunchArgument('forward_speed', default_value='0.15'),
        DeclareLaunchArgument('task', default_value='1'),
        DeclareLaunchArgument('start_y', default_value='auto'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        OpaqueFunction(function=start_simulation),
    ])
