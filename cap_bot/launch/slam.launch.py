"""
SLAM 런치 (실제 로봇)

구성:
  zltech_node          - 모터팀 노드
  rplidar_node         - 라이다 (/scan_raw)
  scan_filter          - /scan_raw → /scan (config/scan_filter.yaml 참조)
  static_transform     - base_link → laser_frame
  cartographer_node    - SLAM
  occupancy_grid_node  - /map 발행

사용법:
  sudo ip link set can0 up type can bitrate 500000
  ros2 launch cap_bot slam.launch.py

  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

라이다: 로봇 중앙, 높이 343mm
필터: config/scan_filter.yaml에서 각도 조정

필요 패키지:
  sudo apt install ros-humble-laser-filters
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_cap_bot = get_package_share_directory('cap_bot')

    cartographer_config_dir = os.path.join(pkg_cap_bot, 'config')
    cartographer_basename = 'cartographer.lua'
    scan_filter_yaml = os.path.join(pkg_cap_bot, 'config', 'scan_filter.yaml')

    return LaunchDescription([
        # 1. 모터팀 노드
        Node(
            package='stm32_bridge',
            executable='stm32_bridge_node',
            name='stm32_bridge_node',
            output='screen',
            parameters=[
                os.path.join(
                    get_package_share_directory('stm32_bridge'),
                    'config', 'params.yaml'
                ),
            ],
        ),

        # 2. RPLiDAR S2 — /scan_raw로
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

        # 3. 필터 체인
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

        # 4. base_link → laser_frame
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['0', '0', '0.343', '0', '0', '0',
                       'base_link', 'laser_frame'],
        ),

        # 5. Cartographer SLAM
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', cartographer_basename,
            ],
        ),

        # 6. Occupancy Grid
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[
                {'use_sim_time': False},
                {'resolution': 0.05},
                {'publish_period_sec': 1.0},
            ],
        ),
    ])