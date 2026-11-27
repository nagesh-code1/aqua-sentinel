"""One command: Gazebo tunnel world + rover + sensors + SLAM + explorer + mission control + dashboard.

  ros2 launch aqua_autonomy mission.launch.py                     # headless, 240 s mission
  ros2 launch aqua_autonomy mission.launch.py gui:=true duration:=300
  then open http://localhost:8080
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('aqua_autonomy')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aqua_gazebo'), 'launch', 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui')}.items())
    # slam_toolbox is a lifecycle node in Jazzy: its own launch file configures + activates it
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(share, 'config', 'slam.yaml'), 'use_sim_time': 'true',
                          'autostart': 'true'}.items())
    st = {'use_sim_time': True}
    autonomy = [
        Node(package='aqua_autonomy', executable='mission_control', output='screen',
             parameters=[st, {'duration_s': ParameterValue(LaunchConfiguration('duration'), value_type=float)}]),
        Node(package='aqua_autonomy', executable='explorer', output='screen', parameters=[st]),
        Node(package='aqua_autonomy', executable='dashboard', output='screen', parameters=[st]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='drain_basic'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('duration', default_value='240.0'),
        sim,
        TimerAction(period=8.0, actions=[slam]),
        TimerAction(period=12.0, actions=autonomy),
    ])
