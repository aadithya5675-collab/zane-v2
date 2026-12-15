from setuptools import setup

setup(
    name='zane_viz', version='0.1.0', packages=['zane_viz'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/zane_viz']),
                ('share/zane_viz', ['package.xml'])],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['map_view = zane_viz.map_view:main']},
)
