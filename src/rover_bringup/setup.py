from setuptools import setup
import os
from glob import glob

package_name = 'rover_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- BU SATIRLARI EKLE ---
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        # MK-mini resmi gorsel agi (git'e girmez): tools/mkmini_mesh_indir.sh
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.STL')),
        (os.path.join('share', package_name, 'models'), glob('models/*.onnx')),
        # -------------------------
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='senin_adin',
    maintainer_email='mail@mail.com',
    description='Rover baslatma paketi',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Eski node varsa kalsın, altına bunu ekle:
            'empty_map_pub = rover_bringup.empty_map:main',
            'geo_map = rover_bringup.geo_map:main',
            'localization_filter = rover_bringup.localization_filter:main',
            'set_datum_auto = rover_bringup.set_datum_auto:main',
            'oak_scan = rover_bringup.oak_scan:main',
            'derinlik_hizala = rover_bringup.derinlik_hizala:main',
            'road_perception = rover_bringup.road_perception:main',
            'person_follower = rover_bringup.person_follower:main',
            'mkmini_aux = rover_bringup.mkmini_aux:main',
            'steer_gate = rover_bringup.steer_gate:main',
            'guc_kayit = rover_bringup.guc_kayit:main',
            'alan_kayit = rover_bringup.alan_kayit:main',
            'donus_yavaslat = rover_bringup.donus_yavaslat:main',
            'engel_fren = rover_bringup.engel_fren:main',
        ],
    },
)