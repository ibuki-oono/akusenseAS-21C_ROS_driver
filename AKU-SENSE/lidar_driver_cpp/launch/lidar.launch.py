from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # インストールされたパッケージ内の config/param.yaml のパスを取得
    config = os.path.join(
        get_package_share_directory('lidar_driver_cpp'),
        'config',
        'param.yaml'
    )

    return LaunchDescription([
        Node(
            package='lidar_driver_cpp',
            executable='lidar_node',
            name='lidar_node',
            parameters=[config], # ここでYAMLファイルを指定して読み込ませる
            output='screen'
        )
    ])