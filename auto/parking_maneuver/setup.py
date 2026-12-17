import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'parking_maneuver'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mattlos',
    maintainer_email='matteo.losa@outlook.com',
    description='Parking maneuver node with Bézier trajectory planning',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'parking_fsm = parking_maneuver.parking_fsm:main',
            'parking_executioner = parking_maneuver.parking_executioner:main',
            'parking_obstacle_monitor = parking_maneuver.parking_obstacle_monitor:main',
            'occupancy_grid_node = parking_maneuver.occupancy_grid_node:main',
        ],
    },
)
