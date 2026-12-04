from glob import glob

from setuptools import setup

package_name = 'living_map_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Bridges ROS 2 cmd_vel and odometry to the ESP32 track controller.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'base_bridge = living_map_base.base_bridge:main',
            'frontier_explorer = living_map_base.frontier_explorer:main',
            'map_tiler = living_map_base.map_tiler:main',
            'beacon_link = living_map_base.beacon_link:main',
            'mqtt_test_bridge = living_map_base.mqtt_test_bridge:main',
        ],
    },
)
