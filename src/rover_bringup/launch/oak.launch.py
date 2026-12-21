"""OAK-D Pro surucusu + oak_scan (engel taramasi).

MK-mini (2026-12-17): base_link = arka aks ortasi, yerden 0.12 m. Kamera on direkte (3B baski):
  govde on kenarindan 71.55 mm iceride, govde ust yuzeyinden 92 mm yukarida, y = 0, egim yok
  -> cam_pos = (0.6445, 0, 0.282), cam_pitch = 0. Ayrintilar urdf/rover.urdf.
Eski arac (asagidaki olculer artik gecersiz, 2026-12-02):
  rover 0.85 x 0.56 m, kamera onde, yerden ~0.60 m.
  base_link yerden ~0.131 m; lens yerden 58 cm -> cam_pos_z = 0.449. Lens kutu onunden 7 cm disarida (merkezden 0.32 ileride), 0.10 sagda (docs/rover_teknik_cizim.html).
  cam_pitch (+ = asagi bakar) zeminden olculur: 2026-12-08, 4 kayittaki 247k zemin noktasina duzlem
  -> +6.17 derece (0.108 rad) asagi, yanal egim -0.26 derece (ihmal). Bkz. harita/oda_20261208/harita_derinlik.py

Kullanim: ros2 launch rover_bringup oak.launch.py [cam_pitch:=0.2]
Kamera + engel taramasi (rover_launch.sh varsayilani): road_perception:=false person_follower:=false
Yalniz goruntu (kor surus): scan:=false road_perception:=false person_follower:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model_env = {'PYTHONPATH': os.pathsep.join(
        p for p in (os.path.expanduser('~/ros2_ws/pydeps'), os.environ.get('PYTHONPATH', '')) if p)}
    bringup = get_package_share_directory('rover_bringup')
    driver = os.path.join(get_package_share_directory('depthai_ros_driver_v3'), 'launch', 'driver.launch.py')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('params_file', default_value=os.path.join(bringup, 'config', 'oak.yaml')),
        DeclareLaunchArgument('cam_pos_x', default_value='0.6445'),
        DeclareLaunchArgument('cam_pos_y', default_value='0.0'),
        DeclareLaunchArgument('cam_pos_z', default_value='0.282'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0'),
        DeclareLaunchArgument('scan', default_value='true'),   # oak_scan engel taramasi (+ algi kaybi durdurmasi)
        DeclareLaunchArgument('road_perception', default_value='true'),
        DeclareLaunchArgument('road_nav2', default_value='false'),
        DeclareLaunchArgument('person_follower', default_value='true'),
    ]
    return LaunchDescription(args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver),
            launch_arguments={
                'params_file': lc('params_file'),
                'parent_frame': 'base_link',
                'cam_pos_x': lc('cam_pos_x'),
                'cam_pos_y': lc('cam_pos_y'),
                'cam_pos_z': lc('cam_pos_z'),
                'cam_pitch': lc('cam_pitch'),
            }.items()),
        Node(
            package='rover_bringup',
            executable='oak_scan',
            name='oak_scan',
            respawn=True, respawn_delay=2.0,   # web'den yeniden baslatma
            condition=IfCondition(lc('scan')),
            output='screen',
            parameters=[{
                'ground_z': -0.12,
                # ROBOTICS preseti derinligi 320x200'e indiriyor: her piksel kullanilir
                # (A/B 2026-12-07: p90 titreme 10.4 -> 7.9 cm)
                'pixel_step': 1,
                'body_box': [-0.15, 0.75, -0.30, 0.30],   # MK-mini govdesi (base_link arka aks)
                # Nav2 engel katmani (2026-12-17): 6 m'ye kadar tara (costmap 5 m'ye kadar yazar,
                # 6 m'ye kadar temizler). 7.5 Hz = derinligin her 2. karesi (islemci payi).
                'range_max': 6.0,
                'rate_hz': 7.5,
            }]),
        Node(
            package='rover_bringup',
            executable='road_perception',
            name='road_perception',
            output='screen',
            condition=IfCondition(lc('road_perception')),
            additional_env=model_env,
            parameters=[{'ground_z': -0.12, 'rate_hz': 5.0, 'range_max': 4.0, 'threads': 2,
                         'nav2': ParameterValue(lc('road_nav2'), value_type=bool)}]),
        Node(
            package='rover_bringup',
            executable='person_follower',
            name='person_follower',
            output='screen',
            condition=IfCondition(lc('person_follower')),
            additional_env=model_env,
            parameters=[{'ground_z': -0.12, 'follow_distance': 1.5, 'threads': 3}]),
    ])
