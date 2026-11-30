"""Jalankan Gazebo Classic + robot pada lintasan pilihan (tanpa kontrol)."""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from line_follower.track_generator import TRACK_NAMES, write_world


def _setup(context, *args, **kwargs):
    track = LaunchConfiguration('track').perform(context)
    width = float(LaunchConfiguration('line_width').perform(context))
    world_dir = os.path.join(tempfile.gettempdir(), 'line_follower_worlds')
    world = write_world(track, world_dir, width)

    desc_share = get_package_share_directory('line_follower_description')
    with open(os.path.join(desc_share, 'urdf', 'line_follower.urdf'), encoding='utf-8') as f:
        robot_description = f.read()
    # Gazebo Classic tidak selalu bisa memetakan package:// -> pakai path file:// absolut.
    robot_description = robot_description.replace(
        'package://line_follower_description/', 'file://' + desc_share + '/')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'gui': LaunchConfiguration('gui'),
            'pause': LaunchConfiguration('pause'),
            'verbose': 'false',
        }.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'line_bot',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])

    return [gazebo, rsp, spawn]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='oval', choices=list(TRACK_NAMES),
                              description='Lintasan: oval | competition | figure8 | flower'),
        DeclareLaunchArgument('line_width', default_value='0.02',
                              description='Lebar garis hitam (m)'),
        DeclareLaunchArgument('gui', default_value='true', description='Tampilkan Gazebo GUI'),
        DeclareLaunchArgument('pause', default_value='false',
                              description='Mulai Gazebo dalam keadaan pause'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.06'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=_setup),
    ])
