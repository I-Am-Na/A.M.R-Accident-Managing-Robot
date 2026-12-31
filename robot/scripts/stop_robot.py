#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    시험 주행용 수동 정지 도구. 미리 켜 두고 Enter를 누르면 로봇을 멈춘다.
               (SAFE_HOLD를 대신하지 않는다. 정식 감시는 amr_failsafe의 책임)
[소속 파트]    robot
[핵심 로직]    1) 미리 연결 -> 2) Enter -> 3) Nav2·도킹 목표 전체 취소 + 속도 0 반복 발행
               -> 4) /odom으로 실제 정지 확인 -> 5) Ctrl+C까지 정지 유지
[입출력 계약]  - Input : 키보드 Enter, /<ns>/odom
               - Output: /<ns>/cmd_vel (0.0), /<ns>/navigate_to_pose, /<ns>/spin,
                         /<ns>/dock, /<ns>/undock 취소,
                         patrol_and_deploy_node/stop_patrol 호출
[의존성/참고]  interface-contract-v1.md 2장(/cmd_vel=0.0, <=1.0s)
               실행: python3 robot/scripts/stop_robot.py robot11
===============================================================================
"""

import select
import sys
import time

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger


class StopRobot(Node):
    """Enter 입력 전에는 아무 명령도 보내지 않고, 입력 후에는 속도 0을 계속 보낸다."""

    def __init__(self, namespace):
        """namespace: 로봇 이름(예: robot11)."""
        super().__init__('stop_robot', namespace=namespace)
        self.speed = None
        self._cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self._cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        # 순찰은 모서리에서 Nav2의 spin을 직접 쓰므로 이동 취소만으로는 회전이 멈추지 않는다.
        self._cancel_spin = self.create_client(CancelGoal, 'spin/_action/cancel_goal')
        # 도킹 중에는 Create3가 스스로 움직이므로 Nav2 취소만으로는 멈추지 않는다.
        self._cancel_dock = self.create_client(CancelGoal, 'dock/_action/cancel_goal')
        self._cancel_undock = self.create_client(CancelGoal, 'undock/_action/cancel_goal')
        # 순찰 중 카메라로 선을 확인하는 동안에는 취소할 목표가 없어, 순찰 자체를 끝낸다.
        self._stop_patrol = self.create_client(Trigger, 'patrol_and_deploy_node/stop_patrol')
        # 로봇의 odom은 BEST_EFFORT일 수 있어, 양쪽 모두 받을 수 있는 센서용 QoS를 쓴다.
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, msg):
        """실제 속도를 기록한다. 회전만 남아 있어도 정지로 보지 않는다."""
        twist = msg.twist.twist
        self.speed = max(abs(twist.linear.x), abs(twist.angular.z))

    def connected(self):
        """로봇이 속도 명령을 받을 준비가 됐고 odom도 들어오면 True."""
        return self._cmd.get_subscription_count() > 0 and self.speed is not None

    def nav_ready(self):
        """Nav2 목표를 취소할 수 있으면 True."""
        return self._cancel.service_is_ready()

    def cancel_goals(self):
        """빈 요청은 진행 중인 모든 목표의 취소를 뜻한다(action_msgs/CancelGoal 규약)."""
        if self.nav_ready():
            self._cancel.call_async(CancelGoal.Request())
        if self._cancel_spin.service_is_ready():
            self._cancel_spin.call_async(CancelGoal.Request())
        if self._cancel_dock.service_is_ready():
            self._cancel_dock.call_async(CancelGoal.Request())
        if self._cancel_undock.service_is_ready():
            self._cancel_undock.call_async(CancelGoal.Request())
        if self._stop_patrol.service_is_ready():
            self._stop_patrol.call_async(Trigger.Request())

    def send_zero(self):
        """속도 0을 한 번 보낸다."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        self._cmd.publish(msg)


def main():
    """연결 확인 -> Enter 대기 -> 정지 유지 순서로 실행한다."""
    if len(sys.argv) != 2:
        sys.exit('사용법: python3 stop_robot.py <로봇 이름>  예) robot11')
    rclpy.init()
    node = StopRobot(sys.argv[1])
    try:
        deadline = time.monotonic() + 15.0
        while not node.connected():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() > deadline:
                sys.exit('로봇에 연결되지 않았습니다. 이 상태로 주행을 시작하지 마세요.')
        print('준비됨. Enter = 정지', flush=True)
        while not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=0.02)

        start = time.monotonic()
        last_cancel = -1.0
        stopped = False
        warned = False
        print('정지 명령 전송 중', flush=True)
        while True:
            elapsed = time.monotonic() - start
            # Nav2(20Hz)가 취소되기 전까지 보내는 속도보다 자주 0을 보내 덮어쓴다.
            node.send_zero()
            if elapsed - last_cancel > 0.2:
                node.cancel_goals()
                last_cancel = elapsed
            rclpy.spin_once(node, timeout_sec=0.01)
            if not stopped and elapsed > 0.1 and node.speed < 0.02:
                stopped = True
                print(f'멈춤 확인 ({elapsed:.1f}초). 계속 정지 유지 중, 끝내려면 Ctrl+C', flush=True)
            elif stopped and node.speed > 0.05:
                stopped = False
                print('다시 움직입니다! 로봇을 들어 올리세요.', flush=True)
            elif not stopped and not warned and elapsed > 1.0:
                # 계약서의 정지 기준 1.0초를 넘기면 소프트웨어 정지를 믿지 않는다.
                warned = True
                print('1초 안에 멈추지 않았습니다! 로봇을 들어 올리세요.', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
