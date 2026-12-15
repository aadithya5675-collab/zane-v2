from setuptools import setup

setup(
    name='zane_dashboard', version='0.1.0', packages=['zane_dashboard'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/zane_dashboard']),
                ('share/zane_dashboard', ['package.xml'])],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['dashboard = zane_dashboard.server:main']},
)
