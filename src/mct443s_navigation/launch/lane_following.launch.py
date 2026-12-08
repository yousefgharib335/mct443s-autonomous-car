from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='camera/image_raw'),
        DeclareLaunchArgument('imu_topic', default_value='imu/data'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('forward_speed', default_value='0.15'),
        DeclareLaunchArgument('row_start', default_value='0.65'),
        DeclareLaunchArgument('row_end', default_value='0.90'),
        DeclareLaunchArgument('course_length', default_value='0.0'),
        DeclareLaunchArgument('finish_heading_distance', default_value='0.0'),
        Node(
            package='mct443s_navigation', executable='lane_detector', output='screen',
            parameters=[{
                'row_start': ParameterValue(LaunchConfiguration('row_start'), value_type=float),
                'row_end': ParameterValue(LaunchConfiguration('row_end'), value_type=float),
            }],
            remappings=[('camera/image_raw', LaunchConfiguration('image_topic'))],
        ),
        Node(
            package='mct443s_navigation', executable='lane_controller', output='screen',
            parameters=[{
                key: ParameterValue(LaunchConfiguration(key), value_type=float)
                for key in ('forward_speed', 'course_length', 'finish_heading_distance')
            }],
            remappings=[
                ('imu/data', LaunchConfiguration('imu_topic')),
                ('cmd_vel', LaunchConfiguration('cmd_vel_topic')),
            ],
        ),
    ])
