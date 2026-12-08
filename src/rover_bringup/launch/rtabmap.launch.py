"""Canli harita: derinlik hizalama + RTAB-Map (izleme modu, rtab_map cercevesi).

Kullanim: ros2 launch rover_bringup rtabmap.launch.py [db:=/root/ros2_ws/kayitlar/harita/rover.db] [yeni:=true]
yeni:=true veritabanini silip sifirdan baslar; false ise kaldigi haritaya ekler (ayni yerde yeniden konumlanir).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration as lc
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover_bringup'), 'config', 'rtabmap.yaml')
    remaps = [('rgb/image', '/reg/rgb'), ('depth/image', '/reg/depth'), ('rgb/camera_info', '/reg/camera_info')]
    rtab = dict(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap', output='screen',
                parameters=[cfg, {'database_path': lc('db')}], remappings=remaps)
    return LaunchDescription([
        DeclareLaunchArgument('db', default_value='/root/ros2_ws/kayitlar/harita/rover.db'),
        DeclareLaunchArgument('yeni', default_value='false'),
        Node(package='rover_bringup', executable='derinlik_hizala', name='derinlik_hizala', output='screen',
             parameters=[{'max_hz': 3.0}]),
        Node(**rtab, arguments=['--delete_db_on_start'], condition=IfCondition(lc('yeni'))),
        Node(**rtab, condition=UnlessCondition(lc('yeni'))),
    ])
