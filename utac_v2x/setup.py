from glob import glob

from setuptools import setup

package_name = 'utac_v2x'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/transport', glob('config/transport/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khadija Dia',
    maintainer_email='todo@todo.todo',
    description='OBU logicielle UTAC : CAM / CPM / DENM en UDP (unicast, broadcast, ad hoc)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'v2x_tx = utac_v2x.v2x_tx:main',
            'v2x_rx = utac_v2x.v2x_rx:main',
        ],
    },
)
