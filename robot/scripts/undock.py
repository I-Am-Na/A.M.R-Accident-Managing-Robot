#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    로봇이 도킹 중이면 도크에서 나오게 한다. 이미 나와 있으면 아무것도 하지 않는다.
[소속 파트]    robot
[핵심 로직]    1) 도킹 여부 확인 -> 2) 3초 예고 -> 3) /undock 전송 -> 4) 라이다가 켜질 때까지 대기
               실패하면 다시 시도하지 않고 종료 코드 1로 끝난다.
               중단: 단독 실행이면 Enter(또는 Ctrl+C)로 이 프로그램이 /undock을 취소하고,
               run_all.py에서는 run_all.py가 Enter를 받아 stop_robot.py로 취소한다.
[입출력 계약]  - Input : /<ns>/dock_status, /<ns>/scan, 키보드 Enter(단독 실행만)
               - Output: /<ns>/undock (Action. interface-contract-v1.md 2장)
[의존성/참고]  irobot_create_msgs, run_all.py가 실행한다.
               실행: python3 robot/scripts/undock.py robot11
===============================================================================
"""

import select
import sys
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

# 로봇이 움직이기 전에 사람이 비키거나 Enter로 멈출 시간(초).
WARNING_TIME = 3.0
# 연결, 후진과 회전(보통 10초쯤), 도크에서 나온 뒤 라이다가 켜지기를 기다리는 시간(초).
CONNECT_TIMEOUT = 15.0
UNDOCK_TIMEOUT = 40.0
SCAN_TIMEOUT = 20.0
# 수락 응답이 CONNECT_TIMEOUT을 넘겼을 때, 취소하려고 응답을 더 기다리는 시간(초).
LATE_TIMEOUT = 30.0
CANCEL_TIMEOUT = 2.0


class UndockRobot(Node):
    """도킹 상태를 보고 필요할 때만 /undock을 한 번 보낸다."""

    def __init__(self, namespace):
        """namespace: 로봇 이름(예: robot11)."""
        super().__init__('undock_robot', namespace=namespace)
        self.docked = None
        self.scan_time = 0.0
        # run_all.py는 stdin 없이 실행하고 Enter를 직접 처리하므로, 터미널일 때만 읽는다.
        self.keyboard = sys.stdin.isatty()
        self.action = ActionClient(self, Undock, 'undock')
        self.cancel_all = self.create_client(CancelGoal, 'undock/_action/cancel_goal')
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
        """
        조건이 참이 될 때까지 통신을 처리한다. 시간이 지나면 False.

        단독 실행 중 Enter를 누르면 Ctrl+C와 똑같이 KeyboardInterrupt를 일으킨다.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.keyboard and select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                raise KeyboardInterrupt
            if condition():
                return True
        return False

    def cancel(self, sent):
        """
        보낸 /undock을 취소한다. 확실히 취소했거나 거절된 명령이면 True.

        sent: send_goal_async()의 결과. 수락 응답이 와야 취소할 수 있으므로 늦더라도 기다린다.
        끝내 오지 않으면 진행 중인 /undock 전체를 취소하고 False를 반환한다(로봇은 수락했는데
        응답만 유실된 경우에 대비). 로봇이 뒤늦게 움직일 수 있으므로 호출자가 알려야 한다.
        """
        # 취소하는 중에 Enter를 또 눌러 취소가 중단되는 일을 막는다.
        self.keyboard = False
        if self.wait(sent.done, LATE_TIMEOUT):
            if not sent.result().accepted:
                return True
            reply = sent.result().cancel_goal_async()
            return self.wait(reply.done, CANCEL_TIMEOUT)
        if self.cancel_all.service_is_ready():
            self.wait(self.cancel_all.call_async(CancelGoal.Request()).done, CANCEL_TIMEOUT)
        return False


def cancel_and_exit(node, sent, reason):
    """언도킹을 취소하고 이유를 출력한 뒤 종료 코드 1로 끝낸다."""
    print(f'{reason} 취소하는 중', flush=True)
    if node.cancel(sent):
        sys.exit('도크에서 나오는 동작을 취소했습니다.')
    sys.exit('취소됐는지 확인하지 못했습니다! 로봇이 뒤늦게 움직일 수 있으니 지켜보세요.')


def main():
    """도크에서 나왔거나 이미 나와 있으면 정상 종료하고, 아니면 이유를 출력하고 끝낸다."""
    if len(sys.argv) != 2:
        sys.exit('사용법: python3 undock.py <로봇 이름>  예) robot11')
    # 기본 설정은 Ctrl+C에서 통신을 먼저 끊어 취소를 보낼 수 없으므로 끈다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = UndockRobot(sys.argv[1])
    sent = None
    try:
        sent = prepare(node)
        if sent is not None:
            finish(node, sent)
    except KeyboardInterrupt:
        # prepare() 도중이면 아직 아무 명령도 보내지 않은 것이다.
        if sent is None:
            sys.exit('도크에서 나오지 않고 멈췄습니다.')
        cancel_and_exit(node, sent, '정지 입력을 받았습니다.')


def prepare(node):
    """도킹 중이면 예고한 뒤 /undock을 보내고 그 결과를 반환한다. 이미 나와 있으면 None."""
    if not node.wait(lambda: node.docked is not None, CONNECT_TIMEOUT):
        sys.exit('도킹 상태를 받지 못했습니다. 로봇 전원과 네트워크를 확인하세요.')
    if not node.docked:
        return None
    if not node.wait(node.action.server_is_ready, CONNECT_TIMEOUT):
        sys.exit('/undock을 찾을 수 없습니다. 로봇의 turtlebot4 서비스를 확인하세요.')
    print(f'{WARNING_TIME:.0f}초 뒤 로봇이 도크에서 뒤로 나와 돕니다. 멈추려면 Enter', flush=True)
    node.wait(lambda: False, WARNING_TIME)
    return node.action.send_goal_async(Undock.Goal())


def finish(node, sent):
    """도크에서 나와 라이다가 켜질 때까지 기다린다. 실패하면 이유를 출력하고 끝낸다."""
    started = time.monotonic()
    if not node.wait(sent.done, CONNECT_TIMEOUT):
        # 여기서 그냥 끝내면, 늦게 수락한 로봇이 아무도 지켜보지 않는 채로 움직인다.
        cancel_and_exit(node, sent, '로봇의 응답이 늦습니다.')
    if not sent.result().accepted:
        sys.exit('로봇이 도크에서 나오라는 명령을 받지 않았습니다.')
    result = sent.result().get_result_async()
    if not node.wait(result.done, UNDOCK_TIMEOUT):
        # 뒤늦게 혼자 움직이지 않도록 취소하고 끝낸다.
        cancel_and_exit(node, sent, '도크에서 나오는 동작이 끝나지 않습니다.')
    if (result.result().status != GoalStatus.STATUS_SUCCEEDED
            or result.result().result.is_docked):
        sys.exit('도크에서 나오지 못했습니다(취소됐거나 막힘).')
    # 주행 노드도 도킹이 풀린 것을 알아야 순찰을 받아들인다.
    if not node.wait(lambda: not node.docked and node.scan_time > started, SCAN_TIMEOUT):
        sys.exit('도크에서 나왔지만 라이다가 켜지지 않았습니다.')
    print('도크에서 나왔습니다.', flush=True)


if __name__ == '__main__':
    main()
