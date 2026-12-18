"""
RPLiDAR S2 단독 실행

토픽 흐름:
  rplidar_node    → /scan_raw  (원본)
  scan_filter     → /scan      (거리 + 각도 컷, scan_filter.yaml 참조)

사용법:
  ros2 launch cap_bot rplidar.launch.py

확인:
  ros2 topic hz /scan
  ros2 topic hz /scan_raw

필터 각도 조정:
  config/scan_filter.yaml 수정. launch 다시 띄우면 적용됨.

필요 패키지:
  sudo apt install ros-humble-laser-filters
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_cap_bot = get_package_share_directory('cap_bot')
    scan_filter_yaml = os.path.join(pkg_cap_bot, 'config', 'scan_filter.yaml')

    return LaunchDescription([
        # 1. RPLiDAR S2 — 원본을 /scan_raw로
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyLIDAR',
                'serial_baudrate': 1000000,
                'frame_id': 'laser_frame',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'DenseBoost',
            }],
            remappings=[('scan', 'scan_raw')],
        ),

        # 2. 필터 체인 (YAML로 설정)
        # ★ 노드 이름은 반드시 scan_to_scan_filter_chain
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            parameters=[scan_filter_yaml],
            remappings=[
                ('scan', 'scan_raw'),
                ('scan_filtered', 'scan'),
            ],
        ),
    ])