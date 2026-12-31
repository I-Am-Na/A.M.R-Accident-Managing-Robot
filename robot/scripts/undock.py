#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    로봇이 도킹 중이면 도크에서 나오게 한다. 이미 나와 있으면 아무것도 하지 않는다.
[소속 파트]    robot
[핵심 로직]    1) 도킹 여부 확인 -> 2) 3초 예고 -> 3) /undock 전송 -> 4) 라이다가 켜질 때까지 대기
               실패하면 다시 시도하지 않고 종료 코드 1로 끝난다.
               중단은 stop_robot.py가 /undock을 취소하는 것으로 한다.
[입출력 계약]  - Input : /<ns>/dock_status, /<ns>/scan
               - Output: /<ns>/undock (Action. interface-contract-v1.md 2장)
[의존성/참고]  irobot_create_msgs, run_all.py가 실행한다.
               실행: python3 robot/scripts/undock.py robot11
===============================================================================
"""

import sys
import time

from action_msgs.msg import GoalStatus
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# 로봇이 움직이기 전에 사람이 비키거나 Enter로 멈출 시간(초).
WARNING_TIME = 3.0
# 연결, 후진과 회전(보통 10초쯤), 도크에서 나온 뒤 라이다가 켜지기를 기다리는 시간(초).
CONNECT_TIMEOUT = 15.0
UNDOCK_TIMEOUT = 40.0
SCAN_TIMEOUT = 20.0


class UndockRobot(Node):
    """도킹 상태를 보고 필요할 때만 /undock을 한 번 보낸다."""

    def __init__(self, namespace):
        """namespace: 로봇 이름(예: robot11)."""
        super().__init__('undock_robot', namespace=namespace)
        self.docked = None
        self.scan_time = 0.0
        self.action = ActionClient(self, Undock, 'undock')
        # 두 토픽 모두 BEST_EFFORT로 온다.
        self.create_subscription(
            DockStatus, 'dock_status', self._on_status, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

    def _on_status(self, msg):
        """도킹 여부를 기억한다."""
        self.docked = msg.is_docked

    def _on_scan(self, _):
        """라이다를 받은 시각을 기억한다."""
        self.scan_time = time.monotonic()

    def wait(self, condition, timeout):
        """조건이 참이 될 때까지 통신을 처리한다. 시간이 지나면 False."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return True
        return False


def main():
    """도크에서 나왔거나 이미 나와 있으면 정상 종료하고, 아니면 이유를 출력하고 끝낸다."""
    if len(sys.argv) != 2:
        sys.exit('사용법: python3 undock.py <로봇 이름>  예) robot11')
    rclpy.init()
    node = UndockRobot(sys.argv[1])
    if not node.wait(lambda: node.docked is not None, CONNECT_TIMEOUT):
        sys.exit('도킹 상태를 받지 못했습니다. 로봇 전원과 네트워크를 확인하세요.')
    if not node.docked:
        return
    if not node.wait(node.action.server_is_ready, CONNECT_TIMEOUT):
        sys.exit('/undock을 찾을 수 없습니다. 로봇의 turtlebot4 서비스를 확인하세요.')
    print(f'{WARNING_TIME:.0f}초 뒤 로봇이 도크에서 뒤로 나와 돕니다. 멈추려면 Enter', flush=True)
    node.wait(lambda: False, WARNING_TIME)

    started = time.monotonic()
    sent = node.action.send_goal_async(Undock.Goal())
    if not node.wait(sent.done, CONNECT_TIMEOUT) or not sent.result().accepted:
        sys.exit('로봇이 도크에서 나오라는 명령을 받지 않았습니다.')
    result = sent.result().get_result_async()
    if not node.wait(result.done, UNDOCK_TIMEOUT):
        # 뒤늦게 혼자 움직이지 않도록 취소하고 끝낸다.
        node.wait(sent.result().cancel_goal_async().done, 2.0)
        sys.exit('도크에서 나오는 동작이 끝나지 않아 취소했습니다.')
    if (result.result().status != GoalStatus.STATUS_SUCCEEDED
            or result.result().result.is_docked):
        sys.exit('도크에서 나오지 못했습니다(취소됐거나 막힘).')
    # 주행 노드도 도킹이 풀린 것을 알아야 순찰을 받아들인다.
    if not node.wait(lambda: not node.docked and node.scan_time > started, SCAN_TIMEOUT):
        sys.exit('도크에서 나왔지만 라이다가 켜지지 않았습니다.')
    print('도크에서 나왔습니다.', flush=True)


if __name__ == '__main__':
    main()
