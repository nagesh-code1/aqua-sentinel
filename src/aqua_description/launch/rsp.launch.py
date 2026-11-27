"""Robot state publisher for AQUA-SENTINEL (used by sim and display launches)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    prefix = LaunchConfiguration('prefix')
    use_sim = LaunchConfiguration('use_sim')
    robot_name = LaunchConfiguration('robot_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    xacro_file = PathJoinSubstitution([FindPackageShare('aqua_description'), 'urdf', 'aqua_sentinel.urdf.xacro'])
    controllers = PathJoinSubstitution([FindPackageShare('aqua_description'), 'config', 'controllers.yaml'])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' prefix:=', prefix, ' use_sim:=', use_sim,
                 ' robot_name:=', robot_name, ' controllers_file:=', controllers]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('prefix', default_value=''),
        DeclareLaunchArgument('use_sim', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='aqua_sentinel'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}]),
    ])
