import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction  # <--- 1. BU IMPORT'U EKLE
import yaml

# NTRIP hesap bilgileri git'e girmez: ~/ros2_ws/ntrip_secrets.yaml (ornek: ntrip_secrets.example.yaml)
NTRIP_SECRETS = os.path.expanduser(os.environ.get('NTRIP_SECRETS', '~/ros2_ws/ntrip_secrets.yaml'))


def ntrip_hesabi():
    """(kullanici, sifre) ya da dosya yoksa None -> NTRIP kapali calisir (RTK yok, GPS calisir).
    NTRIP=0 ortam degiskeni de kapatir (hesap baska yerde kullanilirken; tek oturum izinli)."""
    if os.environ.get('NTRIP', '1') == '0':
        print("[rover.launch] NTRIP=0 -> NTRIP kapali (RTK duzeltmesi yok, GPS tek basina calisir)")
        return None
    try:
        with open(NTRIP_SECRETS) as f:
            d = yaml.safe_load(f)
        return d['ntrip_user'], d['ntrip_pass']
    except (OSError, KeyError, TypeError):
        print(f"[rover.launch] UYARI: {NTRIP_SECRETS} yok/eksik -> NTRIP kapali (RTK duzeltmesi olmayacak)")
        return None

def generate_launch_description():
    pkg_name = 'rover_bringup'
    
    # Dosya yollarını bul
    urdf_file = os.path.join(get_package_share_directory(pkg_name), 'urdf', 'rover.urdf')
    ekf_filter_node_odom_config = os.path.join(get_package_share_directory(pkg_name), 'config', 'ekf_filter_node_odom.yaml')
    ekf_filter_node_map_config = os.path.join(get_package_share_directory(pkg_name), 'config', 'ekf_filter_node_map.yaml')
    navsat_transform_config = os.path.join(get_package_share_directory(pkg_name), 'config', 'navsat_transform.yaml')
    twist_mux_config = os.path.join(get_package_share_directory(pkg_name), 'config', 'twist_mux.yaml')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    ntrip = ntrip_hesabi()


    return LaunchDescription([
        # 1. Robot Modelini Yayınla (URDF)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[twist_mux_config]
        ),
        Node(
            package='rover_bringup',
            executable='geo_map',
            name='geo_map',
            output='screen',
            parameters=[{'map_dir': os.environ.get('SITE_MAP', '~/ros2_ws/maps/active')}]
        ),
        Node(
            package='rover_bringup',
            executable='set_datum_auto',
            name='set_datum_auto',
            output='screen'
        ),
        Node(
            package='bno055',
            executable='bno055',
            name='bno055',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                'connection_type': 'uart',
                'uart_port': '/dev/ttyAMA0',
                'uart_baudrate': 115200,
                'frame_id': 'imu_link',
                'data_query_frequency': 35
            }]
        ),
        # 5. SWEGEO RTK GPS Driver
        Node(
            package='swegeo_driver',
            executable='swegeo_node',
            name='swegeo_gps_driver',
            output='screen',
            parameters=[{
                'port': '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
                'baudrate': 115200,
                'message_type': 'ascii', # alici ASCII (#BESTPOSA/#HEADINGA) veriyor - 2026-10-20 olculdu
                'ntrip_enable': ntrip is not None,
                'ntrip_host': '212.156.70.42',
                'ntrip_port': 2101,
                'ntrip_mountpoint': 'VRSRTCM34',
                'ntrip_user': ntrip[0] if ntrip else '',
                'ntrip_pass': ntrip[1] if ntrip else '',
            }]
        ),

        # ---------------------------------------------
        # 3. LOKAL EKF 
        # ---------------------------------------------
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_odom',
            output='screen',
            parameters=[ekf_filter_node_odom_config],
            remappings=[
                ('odometry/filtered', '/odometry/local')
            ]
        ),
        
        Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[navsat_transform_config,
                    {'yaw_offset': 0.0}], 
        respawn=True,
        respawn_delay=4.0,
        remappings=[
            ('imu', '/gps/imu'),
            ('gps/fix', '/fix'),
            # Kuresel (map) EKF'nin ciktisi olmali: /odometry/gps bu odometrinin cercevesinde
            # yayinlanir. /odometry/local (odom) verilirse GPS noktasi odom cercevesinde cikar,
            # kuresel EKF onu kendi tahmin ettigi map->odom ile donusturur -> kendini besleyen
            # dongu -> EKF iraksar (2026-10-20: map->base_link ~93.000 km, Nav2 "out of bounds").
            ('odometry/filtered', '/odometry/global'),
            ('odometry/gps', '/odometry/gps_raw')
        ],
        arguments=['--ros-args', '--log-level', 'warn']
        ),  

        Node(
            package='rover_bringup',
            executable='localization_filter',
            name='localization_filter',
            output='screen',
            respawn=True,
            respawn_delay=2.0
        ),

        # ---------------------------------------------
        # 4. GLOBAL EKF
        # ---------------------------------------------
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_map',
            output='screen',
            parameters=[ekf_filter_node_map_config],
            remappings=[
                ('odometry/filtered', '/odometry/global')
            ]
        )
    ])