"""Corgi_launch.py with a stair world.

    ros2 launch corgi_sim Corgi_launch_stair.py                       # 9 cm steps
    ros2 launch corgi_sim Corgi_launch_stair.py world:=Corgi_ABAD_stair_h5_d30.wbt

Worlds: Corgi_ABAD_stair_h{5,7,9,12,15}_d30.wbt (riser height in cm, tread
depth in cm). Same robot, floor and start pose as Corgi_ABAD.wbt; the first
riser is 0.6 m ahead of the start.

experiment:=true sets CORGI_EXPERIMENT_MODE=1 (do not pause at start).
"""
import os
import socket

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def _find_free_port(start_port=1234, max_tries=100):
    for port in range(start_port, start_port + max_tries):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if sock.connect_ex(('127.0.0.1', port)) != 0:
                return port
    return start_port


def _setup(context):
    package_dir = get_package_share_directory('corgi_sim')
    world = LaunchConfiguration('world').perform(context)
    world_path = os.path.join(package_dir, 'worlds', world)
    if not os.path.isfile(world_path):
        raise FileNotFoundError(f'world not found: {world_path}')
    experiment = LaunchConfiguration('experiment').perform(context).lower() in ('true', '1')
    webots_port = str(_find_free_port(start_port=int(os.environ.get('WEBOTS_PORT', '1234'))))

    webots = WebotsLauncher(world=world_path, ros2_supervisor=False, port=webots_port)
    robot_driver = WebotsController(
        robot_name='CorgiRobotABAD',
        port=webots_port,
        parameters=[{'robot_description': os.path.join(package_dir, 'resource', 'corgi.urdf')}],
        respawn=True,
    )
    control_panel = Node(
        package='corgi_panel',
        executable='corgi_control_panel',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    actions = []
    if experiment:
        actions.append(SetEnvironmentVariable(name='CORGI_EXPERIMENT_MODE', value='1'))
    actions += [
        webots,
        robot_driver,
        control_panel,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        ),
    ]
    return actions


def generate_launch_description():
    launch_user = os.environ.get('USER') or os.environ.get('USERNAME') or 'root'
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='Corgi_ABAD_stair_h9_d30.wbt',
                              description='stair world file in corgi_sim/worlds'),
        DeclareLaunchArgument('experiment', default_value='false',
                              description='true: do not pause the simulation at start'),
        SetEnvironmentVariable(name='USER', value=launch_user),
        SetEnvironmentVariable(name='USERNAME', value=launch_user),
        OpaqueFunction(function=_setup),
    ])
