from setuptools import find_packages, setup

PACKAGE = 'mct443s_navigation'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/launch', ['launch/lane_following.launch.py']),
    ],
    install_requires=['setuptools'],
    description='Camera lane detection and motion control for the MCT443s mobile robot.',
    entry_points={
        'console_scripts': [
            'lane_detector = mct443s_navigation.lane_detector:main',
            'encoder_sim = mct443s_navigation.encoder_sim:main',
            'ultrasonic_sim = mct443s_navigation.ultrasonic_sim:main',
            'obstacle_detector = mct443s_navigation.obstacle_detector:main',
            'task2_controller = mct443s_navigation.task2_controller:main',
            'imu_heading = mct443s_navigation.imu_heading:main',
            'lane_controller = mct443s_navigation.lane_controller:main',
        ],
    },
)
