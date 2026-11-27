"""Start Gazebo Harmonic, spawn AQUA-SENTINEL, bridge sensors, start controllers + sensor nodes.

  ros2 launch aqua_gazebo sim.launch.py                       # headless test_yard (default)
  ros2 launch aqua_gazebo sim.launch.py gui:=true             # with the Gazebo window
  ros2 launch aqua_gazebo sim.launch.py world:=sensor_lab x:=0 y:=0 yaw:=0
  ros2 launch aqua_gazebo sim.launch.py battery_time_scale:=60   # fast battery drain for demos

If worlds/<world>.hazards.yaml exists it drives the simulated gas/water/temperature sensors.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SPAWN_Z = '0.36'  # wheel bottoms sit 0.32 m below base_link; drop 4 cm onto the floor


def _setup(context):
    gz_share = get_package_share_directory('aqua_gazebo')
    desc_share = get_package_share_directory('aqua_description')
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    robot_name = LaunchConfiguration('robot_name').perform(context)

    world_file = world if world.endswith('.sdf') else os.path.join(gz_share, 'worlds', world + '.sdf')
    if not os.path.isfile(world_file):
        raise RuntimeError(f'world not found: {world_file}')
    hazards = os.path.splitext(world_file)[0] + '.hazards.yaml'
    hazards = hazards if os.path.isfile(hazards) else ''

    gz_args = '-r -v 2 ' + ('' if gui else '-s --headless-rendering ') + world_file
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, 'launch', 'rsp.launch.py')),
        launch_arguments={'use_sim': 'true', 'use_sim_time': 'true', 'robot_name': robot_name}.items())

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', robot_name,
                            '-x', LaunchConfiguration('x').perform(context),
                            '-y', LaunchConfiguration('y').perform(context),
                            '-z', SPAWN_Z, '-Y', LaunchConfiguration('yaw').perform(context)])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(gz_share, 'config', 'bridge.yaml'), 'use_sim_time': True}])
    core_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='core_bridge', output='screen',
                       arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                                  f'/model/{robot_name}/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry'])

    sim_time = {'use_sim_time': True}
    sensors = [
        Node(package='aqua_sensors', executable='sonar_node', output='screen', parameters=[sim_time]),
        Node(package='aqua_sensors', executable='env_sensor_sim', output='screen',
             parameters=[sim_time, {'hazard_file': hazards,
                                    'ground_truth_topic': f'/model/{robot_name}/ground_truth'}]),
        Node(package='aqua_sensors', executable='battery_sim', output='screen',
             parameters=[sim_time, {'time_scale': float(LaunchConfiguration('battery_time_scale').perform(context))}]),
    ]

    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'])
    ddc = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['diff_drive_controller', '--controller-manager-timeout', '60'])

    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gz_share, 'models')),
        gazebo, rsp, core_bridge, bridge, spawn, *sensors,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_yard', description='world name in aqua_gazebo/worlds or .sdf path'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('robot_name', default_value='aqua_sentinel'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('battery_time_scale', default_value='1.0'),
        OpaqueFunction(function=_setup),
    ])
