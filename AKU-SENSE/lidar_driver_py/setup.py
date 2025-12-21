from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'lidar_driver_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # configフォルダ内のyamlファイルを share/パッケージ名/config にインストール
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ibuki_ono',
    maintainer_email='ibuki_ono@todo.todo',
    description='ROS 2 driver for AKU-SENSE LiDAR with auto-reconnection and keep-alive',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_node = lidar_driver_py.lidar_node:main',
        ],
    },
)