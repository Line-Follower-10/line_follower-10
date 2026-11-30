"""Simulasi lengkap: Gazebo + robot + sensor (kamera atau IR) + PID + jendela pop-up."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from line_follower.track_generator import TRACK_NAMES


def _nodes(context):
    pkg = get_package_share_directory('line_follower')
    params = os.path.join(pkg, 'config', 'params.yaml')
    params_ir = os.path.join(pkg, 'config', 'params_ir.yaml')
    sensor = LaunchConfiguration('sensor').perform(context)
    speed = LaunchConfiguration('speed').perform(context)
    view = IfCondition(LaunchConfiguration('view'))
    sim_time = {'use_sim_time': True}

    pid_params = [params, sim_time]
    if speed:                      # kosong = pakai linear_speed dari params.yaml
        pid_params.append({'linear_speed': float(speed)})
    nodes = []

    if sensor == 'ir':
        nodes += [
            Node(package='line_follower', executable='ir_array_sim', output='screen',
                 parameters=[params_ir, sim_time]),
            Node(package='line_follower', executable='ir_line_error', output='screen',
                 parameters=[params_ir, sim_time]),
            Node(package='rqt_image_view', executable='rqt_image_view',
                 name='ir_debug_view', arguments=['/ir_debug'], condition=view),
            Node(package='rqt_image_view', executable='rqt_image_view',
                 name='ir_bars_view', arguments=['/ir_view'], condition=view),
        ]
    else:
        nodes += [
            Node(package='line_follower', executable='line_detector', output='screen',
                 parameters=[params, sim_time]),
            Node(package='rqt_image_view', executable='rqt_image_view',
                 arguments=['/line_debug'], condition=view),
        ]
    nodes.append(Node(package='line_follower', executable='pid_controller',
                      output='screen', parameters=pid_params))
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory('line_follower')

    args = [
        DeclareLaunchArgument('track', default_value='oval', choices=list(TRACK_NAMES),
                              description='Lintasan: oval | competition | figure8 | flower'),
        DeclareLaunchArgument('sensor', default_value='camera', choices=['camera', 'ir'],
                              description='Sumber deteksi garis: camera | ir (5 sensor IR)'),
        DeclareLaunchArgument('speed', default_value='',
                              description='Kecepatan maju (m/s); kosong = params.yaml'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('pause', default_value='false', description='Mulai pause'),
        DeclareLaunchArgument('view', default_value='true',
                              description='Buka jendela pop-up (rqt_image_view)'),
        DeclareLaunchArgument('line_width', default_value='0.02',
                              description='Lebar garis (m)'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'track': LaunchConfiguration('track'),
            'gui': LaunchConfiguration('gui'),
            'pause': LaunchConfiguration('pause'),
            'line_width': LaunchConfiguration('line_width'),
        }.items())

    return LaunchDescription(args + [sim, OpaqueFunction(function=_nodes)])
