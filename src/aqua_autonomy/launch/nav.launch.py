"""Nav2 servers on top of the live SLAM map (SLAM and the rover must already be running)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

SERVERS = [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
           ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator')]


def generate_launch_description():
    params = os.path.join(get_package_share_directory('aqua_autonomy'), 'config', 'nav2.yaml')
    nodes = [Node(package=pkg, executable=exe, name=exe, output='screen', parameters=[params])
             for pkg, exe in SERVERS]
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                   output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                                                 'node_names': [exe for _, exe in SERVERS]}])
    return LaunchDescription([*nodes, manager])
