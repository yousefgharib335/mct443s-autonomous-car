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


# Simulated lens position, in meters. The height is above the floor. It is set
# by choice and differs from the CAD, which draws the lens at 0.113 m.
CAMERA_X = 0.190
CAMERA_HEIGHT = 0.079
# Match horizontal_fov, width and height of front_camera in config/gazebo.xml.
CAMERA_FOV = 0.9791
CAMERA_ASPECT = 180 / 320
# Lane detection uses the image rows that show this much floor either side of
# the camera: enough to hold both tapes, too little to reach the next lane.
VISIBLE_HALF_WIDTH = (0.50, 0.28)

# Drive this far past the finish line, to cover wheel odometry error.
FINISH_MARGIN = 0.08

# Files and Task 2 settings for each obstacle sensor. The ultrasonic switches
# later: beyond 1.2 m its beam is wide enough to reach the next lane's obstacle.
# Position is x and z in base_link, as in the model file.
OBSTACLE_SENSORS = {
    'ultrasonic': {
        'model': 'task2_ultrasonic.xml', 'bridge': 'task2_ultrasonic_bridge.yaml',
        'gazebo_name': 'ultrasonic',
        'position': (0.1398, 0.0533), 'switch_range': 1.10,
    },
    'lidar': {
        'model': 'task2_lidar.xml', 'bridge': 'task2_bridge.yaml', 'gazebo_name': 'lane_lidar',
        'position': (0.185, 0.055), 'switch_range': 1.83,
    },
}


def detection_rows(pitch):
    """Image row fractions covering VISIBLE_HALF_WIDTH on a flat floor."""
    half_image = math.tan(CAMERA_FOV / 2)
    rows = []
    for half_width in VISIBLE_HALF_WIDTH:
        depth = half_width / half_image
        slope = (CAMERA_HEIGHT / depth - math.sin(pitch)) / math.cos(pitch)
        rows.append(0.5 + slope / (2 * half_image * CAMERA_ASPECT))
    if rows[0] < 0.0 or rows[1] > 1.0:
        raise ValueError(
            f'A camera pitched {math.degrees(pitch):.1f} degrees down cannot see both tapes. '
            'Use a smaller camera_pitch_deg.'
        )
    return {'row_start': rows[0], 'row_end': rows[1]}


def camera_view(pitch):
    """Floor half-width in view and its distance ahead of base_link, at the middle row."""
    rows = detection_rows(pitch)
    half_image = math.tan(CAMERA_FOV / 2)
    middle = (rows['row_start'] + rows['row_end']) / 2
    angle = math.atan((2 * middle - 1) * half_image * CAMERA_ASPECT)
    reach = CAMERA_HEIGHT / math.sin(pitch + angle)
    return {
        'view_half_width': reach * math.cos(angle) * half_image,
        'view_distance': CAMERA_X + reach * math.cos(pitch + angle),
    }


def finish_view_distance(pitch):
    """Distance before the finish where the tape may already have left the detection rows."""
    return camera_view(pitch)['view_distance'] + 0.25


def base_link_pose(robot):
    """Height of base_link above the floor and its nose-down pitch."""
    origin = robot.find("joint[@name='base_footprint_joint']/origin")
    return float(origin.get('xyz').split()[2]), float(origin.get('rpy').split()[1])


def sensor_mount_x(robot, x, z):
    """Distance ahead of the car's floor origin of a point given in base_link."""
    _, tilt = base_link_pose(robot)
    return x * math.cos(tilt) + z * math.sin(tilt)


def make_world(sim_share, description_share, output, start_y, start_yaw, pitch, noise, task=1,
               obstacle_sensor='ultrasonic'):
    urdf = ET.parse(description_share / 'urdf/car.urdf')
    robot = urdf.getroot()
    robot.extend(ET.parse(sim_share / 'config/task1_camera.xml').getroot())
    robot.find("joint[@name='camera_optical_joint']/parent").set('link', 'lane_camera_link')
    # Camera height and pitch are relative to the floor, so take out the car's own tilt.
    base_height, tilt = base_link_pose(robot)
    drop = CAMERA_HEIGHT - base_height
    lens_x = CAMERA_X * math.cos(tilt) - drop * math.sin(tilt)
    lens_z = CAMERA_X * math.sin(tilt) + drop * math.cos(tilt)
    robot.find("joint[@name='lane_camera_mount']/origin").attrib.update(
        xyz=f'{lens_x} 0 {lens_z}', rpy=f'0 {pitch - tilt} 0')
    if task == 2:
        robot.extend(ET.parse(sim_share / 'config' / OBSTACLE_SENSORS[obstacle_sensor]['model']).getroot())
        # The rays stand in for a beam that a smooth floor does not echo, so keep them level.
        for name in ('ultrasonic_mount', 'lidar_mount'):
            mount = robot.find(f"joint[@name='{name}']/origin")
            if mount is not None:
                mount.set('rpy', f'0 {-tilt} 0')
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
    if not noise:
        for parent in list(robot.iter()):
            for item in parent.findall('noise'):
                parent.remove(item)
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
        expected_sensors.add(OBSTACLE_SENSORS[obstacle_sensor]['gazebo_name'])
    missing = expected_sensors - {item.get('name') for item in model.iter('sensor')}
    if missing:
        raise ValueError(f'SDFormat dropped car sensors: {sorted(missing)}')
    if model.find('link[@name="base_footprint"]') is None:
        raise ValueError('SDFormat did not preserve base_footprint as a physical link')
    # URDF has no ball joint, so the model file has a fixed one in its place.
    ball = model.find("joint[@name='caster_ball_joint']")
    if ball is None or ball.get('type') != 'fixed':
        raise ValueError('SDFormat did not preserve the caster ball joint')
    ball.set('type', 'ball')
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


def navigation_nodes(task, lane_share, start_y, start_yaw, rows, view, finish_distance,
                     obstacle_sensor, noise, mount_x, seed, estimator):
    enabled = IfCondition(LaunchConfiguration('lane_following'))
    speed = LaunchConfiguration('forward_speed')
    # The gyro has no absolute heading, as on the real MPU6050.
    imu_heading = Node(
        package='mct443s_navigation', executable='imu_heading', output='screen',
        condition=enabled,
    )
    if task == 1:
        return [imu_heading, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lane_share / 'launch/lane_following.launch.py')),
            launch_arguments={
                'forward_speed': speed,
                'estimator': estimator,
                **{key: str(value) for key, value in {**rows, **view}.items()},
                'course_length': str(10.0 + FINISH_MARGIN),
                'finish_heading_distance': str(finish_distance + FINISH_MARGIN),
            }.items(),
            condition=enabled,
        )]
    nodes = []
    if obstacle_sensor == 'ultrasonic':
        nodes.append(Node(
            package='mct443s_navigation', executable='ultrasonic_sim', output='screen',
            parameters=[{'seed': seed} if noise else {'noise_stddev': 0.0, 'missed_echo_rate': 0.0}],
            condition=enabled,
        ))
    return nodes + [
        imu_heading,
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
                'estimator': estimator,
                'start_y': start_y,
                'start_yaw': start_yaw,
                **view,
                'finish_view_distance': finish_distance,
                'finish_margin': FINISH_MARGIN,
                'sensor_mount_x': mount_x,
                'switch_range': OBSTACLE_SENSORS[obstacle_sensor]['switch_range'],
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
    estimator = LaunchConfiguration('estimator').perform(context)
    if estimator not in ('ekf', 'fixed_gain'):
        raise ValueError('estimator must be ekf or fixed_gain')
    obstacle_sensor = LaunchConfiguration('obstacle_sensor').perform(context)
    if obstacle_sensor not in OBSTACLE_SENSORS:
        raise ValueError(f'obstacle_sensor must be one of {sorted(OBSTACLE_SENSORS)}')
    start_y_arg = LaunchConfiguration('start_y').perform(context)
    start_y = (-0.2 if task == 2 else 0.0) if start_y_arg == 'auto' else float(start_y_arg)
    start_yaw = float(LaunchConfiguration('start_yaw').perform(context))
    pitch = math.radians(float(LaunchConfiguration('camera_pitch_deg').perform(context)))
    rows = detection_rows(pitch)
    seed = int(LaunchConfiguration('noise_seed').perform(context))
    noise = IfCondition(LaunchConfiguration('sensor_noise')).evaluate(context)
    if not all(math.isfinite(value) for value in (start_y, start_yaw)):
        raise ValueError('Start position and heading must be finite.')

    work = TemporaryDirectory(prefix='mct443s_gazebo_')
    path, description = make_world(
        sim_share, description_share, Path(work.name), start_y, start_yaw, pitch, noise, task,
        obstacle_sensor)
    mount_x = sensor_mount_x(ET.parse(description_share / 'urdf/car.urdf').getroot(),
                             *OBSTACLE_SENSORS[obstacle_sensor]['position'])
    bridge_config = sim_share / 'config/bridge.yaml'
    if task == 2:
        task2_config = Path(work.name) / 'bridge.yaml'
        task2_config.write_text(bridge_config.read_text() + '\n' +
                                (sim_share / 'config' / OBSTACLE_SENSORS[obstacle_sensor]['bridge']).read_text())
        bridge_config = task2_config
    gui = IfCondition(LaunchConfiguration('gui')).evaluate(context)
    command = ['gz', 'sim', '-r', '-v', '3']
    if seed:
        command.extend(['--seed', str(seed)])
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
        LogInfo(msg=f'Position estimate: {estimator}'),
        simulator,
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='gazebo_bridge', output='screen',
            parameters=[{'config_file': str(bridge_config)}],
        ),
        # Runs without lane_following too, because it is the source of /odom.
        Node(
            package='mct443s_navigation', executable='encoder_sim', output='screen',
            parameters=[{'seed': seed} if noise else {
                'ticks_per_revolution': 0, 'scale_error_stddev': 0.0, 'slip_stddev': 0.0}],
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
        *navigation_nodes(task, lane_share, start_y, start_yaw, rows, camera_view(pitch),
                          finish_view_distance(pitch), obstacle_sensor, noise, mount_x, seed, estimator),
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
        DeclareLaunchArgument('camera_pitch_deg', default_value='15.0'),
        DeclareLaunchArgument('obstacle_sensor', default_value='ultrasonic'),
        DeclareLaunchArgument('sensor_noise', default_value='true'),
        DeclareLaunchArgument('noise_seed', default_value='0'),
        DeclareLaunchArgument('estimator', default_value='ekf'),
        OpaqueFunction(function=start_simulation),
    ])
