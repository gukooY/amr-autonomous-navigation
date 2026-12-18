"""
Navigation 런치 (실제 로봇) — RealSense 제거 버전

이중맵 아키텍처:
  - 실제 맵  → /map           → AMCL 위치 추정용
  - 보정맵   → /map_rectified → 글로벌 플래너 static_layer용
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_cap_bot      = get_package_share_directory('cap_bot')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(pkg_cap_bot, 'maps', 'server_room_v1.yaml')
    nav2_params = os.path.join(pkg_cap_bot, 'config', 'nav2_params.yaml')
    scan_filter_config = os.path.join(pkg_cap_bot, 'config', 'scan_filter.yaml')

    map_arg = DeclareLaunchArgument(
        'map', default_value=default_map,
        description='실제 맵 파일 경로 (.yaml) — AMCL용'
    )

    return LaunchDescription([
        map_arg,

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

        # 2. RPLiDAR S2 → /scan_raw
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
            remappings=[
                ('scan', 'scan_raw'),
            ],
        ),

        # 3. Scan Filter Chain
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            output='screen',
            parameters=[scan_filter_config],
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

        # 5. Nav2 bringup — 메인 map_server는 여기서 실제 맵을 /map으로 발행
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': nav2_params,
                'use_sim_time': 'False',
                'autostart': 'True',
                'use_composition': 'False',
            }.items(),
        ),

        # 6. costmap_cleaner
        Node(
            package='cap_bot',
            executable='costmap_cleaner.py',
            name='costmap_cleaner',
            output='screen',
            parameters=[{'clear_period_sec': 10.0}],
        ),

        # 7. 자율주행 통합 노드
        Node(
            package='cap_bot',
            executable='drive_node.py',
            name='drive_node',
            output='screen',
        ),

        # ==========================================================
        # 8. ★ 보정맵 전용 map_server — /map_rectified 발행
        #     글로벌 코스트맵의 static_layer가 이걸 구독함
        # ==========================================================
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server_rectified',
            output='screen',
            parameters=[nav2_params],
        ),

        # 9. 보정맵 map_server 라이프사이클 관리
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_rectified',
            output='screen',
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'node_names': ['map_server_rectified']},
            ],
        ),
    ])