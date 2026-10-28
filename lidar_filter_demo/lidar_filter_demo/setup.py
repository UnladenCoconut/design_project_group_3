from glob import glob
from setuptools import setup

setup(
    name='lidar_filter_demo',
    version='0.1.0',
    packages=['lidar_filter_demo'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/lidar_filter_demo']),
        ('share/lidar_filter_demo', ['package.xml', 'LICENSE']),
        ('share/lidar_filter_demo/launch', glob('launch/*.py')),
        ('share/lidar_filter_demo/config', glob('config/*.yaml')),
        ('share/lidar_filter_demo/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yuzhou Li',
    maintainer_email='student@example.com',
    description='Live LiDAR filtering and RViz obstacle buffer',
    license='Apache-2.0',
    entry_points={'console_scripts': ['filter_demo = lidar_filter_demo.node:main']},
)
