import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'v2v_bench'

setup(
    name=package_name,
    version='0.5.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
        (os.path.join('share', package_name, 'config', 'lidar'), glob('config/lidar/*.yaml')),
        (os.path.join('share', package_name, 'config', 'reseau'), glob('config/reseau/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'web'), glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khadija',
    maintainer_email='todo@todo.todo',
    description='Banc de test V2V : LiDAR -> alerte obstacle -> WebSocket/UDP, mesure de latence',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ws_bench = v2v_bench.ws_bench:main',
            'udp_bench = v2v_bench.udp_bench:main',
            'lidar_objects = v2v_bench.lidar_objects:main',
            'obstacle_alert = v2v_bench.obstacle_alert:main',
            'alert_receiver = v2v_bench.alert_receiver:main',
            'cam_etsi = v2v_bench.cam_etsi:main',
            'v2x_link = v2v_bench.v2x_link:main',
            'campagne = v2v_bench.campagne:main',
            'analyse = v2v_bench.analyse:main',
        ],
    },
)
