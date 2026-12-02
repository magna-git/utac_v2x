import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    role = LaunchConfiguration('role').perform(context)            # tx | rx
    vehicle = LaunchConfiguration('vehicle').perform(context)      # ami | vikibox | ...
    transport = LaunchConfiguration('transport').perform(context)  # unicast | broadcast | adhoc
    share = get_package_share_directory('utac_v2x')
    vehicle_yaml = os.path.join(share, 'config', f'{vehicle}.yaml')
    transport_yaml = os.path.join(share, 'config', 'transport', f'{transport}.yaml')
    for f in (vehicle_yaml, transport_yaml):
        if not os.path.isfile(f):
            raise FileNotFoundError(f'config introuvable : {f}')
    return [Node(package='utac_v2x', executable=f'v2x_{role}', name=f'v2x_{role}',
                 output='screen', parameters=[vehicle_yaml, transport_yaml])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('role', default_value='tx', description='tx | rx'),
        DeclareLaunchArgument('vehicle', default_value='ami', description='nom du YAML dans config/'),
        DeclareLaunchArgument('transport', default_value='unicast',
                              description='unicast | broadcast | adhoc'),
        OpaqueFunction(function=setup),
    ])
