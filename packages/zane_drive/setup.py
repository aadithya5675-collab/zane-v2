from setuptools import setup

setup(
    name='zane_drive',
    version='0.1.0',
    packages=['zane_drive'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/zane_drive']),
        ('share/zane_drive', ['package.xml']),
        ('share/zane_drive/config', ['config/esc.yaml', 'config/forward_avoid.yaml', 'config/forward_avoid_arena.yaml', 'config/stm.yaml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['esc_driver = zane_drive.esc_driver:main',
                                    'forward_avoid = zane_drive.forward_avoid:main',
                                    'gyro_odom = zane_drive.gyro_odom:main',
                                    'stm_bridge = zane_drive.stm_bridge:main',
                                    'auto_launcher = zane_drive.auto_launcher:main',
                                    'level_scan = zane_drive.level_scan:main',
                                    'camera_hazards = zane_drive.camera_hazards:main']},
)
