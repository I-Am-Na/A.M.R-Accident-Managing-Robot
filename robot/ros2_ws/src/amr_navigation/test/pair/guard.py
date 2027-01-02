"""
===============================================================================
[파일 역할] 두 PC 시험에서 Nav2 최종 속도를 실제 구동기 형식에 맞추고 정지를 감시한다.
[소속 파트] robot / AMR 실물 시험
[핵심 로직] 구독자 대조 → 승인 시 충돌 감시 출력 전달 → 단절 시 0속도와 취소 유지
[입출력 계약] pair_nav_vel(TwistStamped) → cmd_vel(Twist 또는 실물 TwistStamped)
[의존성/참고] 계약 §1.3·2, SDD §3.3, pair_keepout.launch.py
[안전 동작] 구독자·타입 변경, 부모 지연, 잘못된 속도는 회차 종료까지 차단한다.
[실행 조건] inspect는 조회만 한다. 주행 시 session.py의 생존 신호가 필요하다.
===============================================================================
"""
import math
import os
import select
import signal
import sys
from time import monotonic

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

TYPES = {'geometry_msgs/msg/Twist': Twist, 'geometry_msgs/msg/TwistStamped': TwistStamped}


def identity(endpoint):
    """같은 이름의 다른 로봇을 제외하기 위해 절대 노드명을 만든다."""
    return endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name


def receiver(endpoints, target):
    """명시적으로 확인한 구동기 한 개와 단일 타입만 허용한다. 기록기는 제외한다."""
    matches = [e for e in endpoints if identity(e) == target]
    if len(matches) != 1 or any(s in target.lower() for s in ('rosbag', 'record', 'echo', 'rviz')):
        return None
    types = {e.topic_type for e in endpoints}
    return TYPES.get(matches[0].topic_type) if len(types) == 1 else None


class Guard(Node):
    """유일한 실물 속도 발행기다. 부모 프로세스와 별개로 계속 정지를 요청한다."""

    def __init__(self, ns, target):
        """실물 구독자 확인 전에는 cmd_vel 발행기를 만들지 않는다."""
        super().__init__('pair_guard', namespace=ns)
        self.target = target
        self.output = None
        self.enabled = False
        self.deadline = self.last_odom = self.last_motion = -math.inf
        self.failure = ''
        self.topic = '/' + ns + '/cmd_vel'
        self.source = '/' + ns + '/pair_nav_vel'
        self.cancel = [self.create_client(CancelGoal, action + '/_action/cancel_goal')
                       for action in ('navigate_to_pose', 'spin', 'dock', 'undock')]
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        # 최종 출력 한 건만 보관한다. 밀린 비영속 속도 명령은 재생하지 않는다.
        self.create_subscription(TwistStamped, 'pair_nav_vel', self.forward, 1)

    def odom(self, msg):
        """센서 큐 지연을 포함한 최근 실측 시각만 인정한다."""
        if -.1 <= self.age(msg) <= .5:
            self.last_odom = monotonic()

    def age(self, msg):
        """ROS 센서 시각 차이를 초로 계산한다."""
        return (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9

    def endpoints_ok(self):
        """Nav2 최종 발행자 및 속도 소비자 타입과 다른 제어기 유무를 확인한다."""
        kind = receiver(self.get_subscriptions_info_by_topic(self.topic), self.target)
        sources = self.get_publishers_info_by_topic(self.source)
        outputs = self.get_publishers_info_by_topic(self.topic)
        if (not kind or len(sources) != 1 or sources[0].node_name != 'collision_monitor'
                or sources[0].topic_type != 'geometry_msgs/msg/TwistStamped'
                or any(identity(e) != self.get_fully_qualified_name() for e in outputs)):
            return False
        if self.output is None:
            self.kind = kind
            self.output = self.create_publisher(kind, 'cmd_vel', 1)
            print('실물 속도 수신', self.target, kind.__name__, file=sys.stderr)
        return kind is self.kind and self.output.get_subscription_count() > 0 and len(outputs) == 1

    def zero(self):
        """수신 형식에 맞는 정지 명령을 발행한다."""
        msg = self.kind()
        if self.kind is TwistStamped:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
        self.output.publish(msg)

    def forward(self, msg):
        """주행 허가와 유효 시각을 함께 확인하고 최신 충돌 감시 결과만 전달한다."""
        if not self.enabled or self.failure or monotonic() >= self.deadline:
            return
        v = msg.twist
        values = (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)
        if not -.1 <= self.age(msg) <= .25 or not all(map(math.isfinite, values)):
            self.failure = '오래되거나 유효하지 않은 속도'
            return
        self.output.publish(msg if self.kind is TwistStamped else v)
        self.last_motion = monotonic() if any(values) else -math.inf

    def monitor(self):
        """부모의 승인과 상태를 0.5초 이내에 갱신하지 못하면 정지한다."""
        self.deadline = monotonic() + .5
        check = 0
        while monotonic() < self.deadline and not self.failure:
            if select.select([0], [], [], 0)[0]:
                data = os.read(0, 1024)
                if not data or any(c not in b'.M' for c in data):
                    return
                if self.enabled and data[-1:] != b'M':
                    self.zero()
                    self.last_motion = -math.inf
                self.enabled = data[-1:] == b'M'
                self.deadline = monotonic() + .5
            now = monotonic()
            if now >= check:
                if not self.endpoints_ok():
                    self.failure = '구독자·출력 경로 변경'
                    return
                check = now + .15
            if now - self.last_odom > .5:
                self.failure = 'odom 단절'
                return
            if self.last_motion > 0 and now - self.last_motion > .25:
                self.zero()
                self.last_motion = -math.inf
            rclpy.spin_once(self, timeout_sec=.01)

    def hold(self):
        """부모가 복구돼도 재출발하지 않는다. 도킹 등 별도 액션도 취소한다."""
        self.enabled = False
        # 반복 발행 도중 ROS 컨텍스트가 먼저 파괴되지 않도록 해제 신호를 직접 받는다.
        released = False

        def release(signum, frame):
            """ROS 메시지 변환을 중간에 끊지 않고 다음 반복에서 종료한다."""
            nonlocal released
            released = True

        signal.signal(signal.SIGTERM, release)
        signal.signal(signal.SIGINT, release)
        os.close(0)
        self.zero()
        print('정지 유지 중', self.failure or '부모 종료 또는 시간 초과', file=sys.stderr)
        cancel = 0
        while rclpy.ok() and not released:
            self.zero()
            if monotonic() >= cancel:
                for client in self.cancel:
                    if client.service_is_ready():
                        client.call_async(CancelGoal.Request())
                cancel = monotonic() + .15
            rclpy.spin_once(self, timeout_sec=.015)


def main():
    """inspect는 구독자만 표시하고, 실물 모드는 양쪽 준비 완료 후 감시한다."""
    ns, target = sys.argv[1:]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    if target == 'inspect':
        node = Node('pair_inspect', namespace=ns)
        end = monotonic() + 5
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        targets = node.get_subscriptions_info_by_topic('/' + ns + '/cmd_vel')
        for item in targets:
            print(identity(item), item.topic_type)
        if not targets:
            raise RuntimeError('구독자 없음. 서버 및 도메인 확인')
        return
    node = Guard(ns, target)
    end = monotonic() + 25
    while not node.endpoints_ok() or monotonic() - node.last_odom > .5:
        rclpy.spin_once(node, timeout_sec=.05)
        if monotonic() > end:
            raise RuntimeError('구동기·속도 형식·충돌 감시·odom 확인 필요')
    print('READY', flush=True)
    while not select.select([0], [], [], .01)[0]:
        rclpy.spin_once(node, timeout_sec=.01)
    if os.read(0, 1) == b'+':
        try:
            node.monitor()
        finally:
            node.hold()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
