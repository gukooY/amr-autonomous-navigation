#!/usr/bin/env python3
"""
costmap_cleaner — 로컬 및 글로벌 코스트맵 주기적 자동 클리어

배경:
  Nav2 코스트맵에 카메라/라이다 노이즈가 한 번 마킹되면
  센서 FOV가 그 자리를 다시 비추지 않는 한 영원히 안 지워진다
  (특히 로봇이 정지 중일 때 사람이 지나간 흔적이 잘 남음).

동작:
  - 지정된 주기(10초)마다 로컬 및 글로벌 코스트맵 클리어 서비스 호출
  - 진짜 장애물은 0.1초 안에 센서가 다시 마킹하므로 안전
  - 잔상은 설정한 주기 이상 맵에 남아있지 못함

파라미터:
  - clear_period_sec : 클리어 주기(초). 기본 10.0
                      너무 짧으면(<2s) costmap이 항상 비어 보일 수 있음
                      너무 길면 잔상 누적 시간이 길어짐
"""

import rclpy
from rclpy.node import Node
from nav2_msgs.srv import ClearEntireCostmap


class CostmapCleaner(Node):
    def __init__(self):
        super().__init__('costmap_cleaner')

        self.declare_parameter('clear_period_sec', 10.0)
        self.period = self.get_parameter(
            'clear_period_sec'
        ).get_parameter_value().double_value

        # 로컬 코스트맵 클라이언트
        self.cli_local = self.create_client(
            ClearEntireCostmap,
            '/local_costmap/clear_entirely_local_costmap'
        )
        
        # 글로벌 코스트맵 클라이언트 (★추가됨)
        self.cli_global = self.create_client(
            ClearEntireCostmap,
            '/global_costmap/clear_entirely_global_costmap'
        )

        self.get_logger().info(
            f'costmap_cleaner: 코스트맵 클리어 서비스 대기 중...'
        )
        
        # 두 서비스가 모두 뜰 때까지 대기
        while not self.cli_local.wait_for_service(timeout_sec=2.0) or \
              not self.cli_global.wait_for_service(timeout_sec=2.0):
            self.get_logger().info(
                '서비스 대기 중 (Nav2 lifecycle 활성화 대기)...'
            )

        self.timer = self.create_timer(self.period, self._on_tick)
        self.get_logger().info(
            f'costmap_cleaner 시작: {self.period:.1f}s 주기로 로컬/글로벌 코스트맵 클리어'
        )

    def _on_tick(self):
        req = ClearEntireCostmap.Request()
        
        # 로컬 클리어 요청
        future_local = self.cli_local.call_async(req)
        future_local.add_done_callback(self._on_response_local)
        
        # 글로벌 클리어 요청 (★추가됨)
        future_global = self.cli_global.call_async(req)
        future_global.add_done_callback(self._on_response_global)

    def _on_response_local(self, future):
        try:
            future.result()
            self.get_logger().debug('로컬 코스트맵 클리어 완료')
        except Exception as e:
            self.get_logger().warn(f'로컬 클리어 실패: {e}')

    def _on_response_global(self, future):
        try:
            future.result()
            self.get_logger().debug('글로벌 코스트맵 클리어 완료')
        except Exception as e:
            self.get_logger().warn(f'글로벌 클리어 실패: {e}')


def main():
    rclpy.init()
    node = CostmapCleaner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()