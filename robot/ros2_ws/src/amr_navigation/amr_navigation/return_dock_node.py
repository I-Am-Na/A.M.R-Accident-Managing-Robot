"""
===============================================================================
[파일 역할]    return_dock_core의 판단을 Nav2·Create3 도킹·보고 토픽에 연결하는 노드
[소속 파트]    robot
[핵심 로직]    1) 관제 명령 JSON 수신 -> 2) core 판단(Nav2 준비 전이면 승인 보관)
               -> 3) 주행·도킹·취소·ack 발행
[입출력 계약]  - Input : /amr/ws_command(return_dock 등 계약 WS JSON), /amcl_pose, /dock_status
               - Output: /navigate_to_pose, /dock, /amr/mission_ack(RETURN_DOCK)
               ※ /amr/* 는 계약서에 없는 PC 내부 토픽 (팀 합의 필요)
               ※ 로봇과 주고받는 이름은 앞에 '/'를 붙이지 않는다. 실행 시 로봇 이름을 주면
                 /robot3/dock(R1), /robot11/dock(R2)처럼 앞에 붙는다 (main 순찰 노드와 같은 방식)
[의존성/참고]  rclpy, nav2_msgs, irobot_create_msgs / 계약서 2장·3.1, SDD 3.1.1
               ※ SDD는 이 기능을 patrol_and_deploy_node에 배정. 둘이 동시에 처리하면 안 됨
===============================================================================
"""

from datetime import datetime
import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock as DockAction
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from amr_navigation.return_dock_core import Ack, Cancel, Dock, Navigate, ReturnDockCore


class ReturnDockNode(Node):
    """R1(DOMAIN 3)과 R2(DOMAIN 4)에서 각각 하나씩 실행하는 복귀·도킹 노드."""

    def __init__(self, **kwargs):
        super().__init__('return_dock_node', **kwargs)
        self.declare_parameter('robot_id', '')
        self.declare_parameter('dock_approach_pose', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('return_timeout_sec', 120.0)
        self.declare_parameter('nav_wait_sec', 5.0)
        self._robot_id = self.get_parameter('robot_id').value
        if self._robot_id not in ('R1', 'R2'):
            raise ValueError('robot_id는 R1 또는 R2여야 합니다.')
        # 좌표 미설정 시 임의 위치로 움직이지 않도록 빈 값으로 두고 복귀를 거절한다.
        self._dock_pose = list(self.get_parameter_or(
            'dock_approach_pose',
            Parameter('dock_approach_pose', Parameter.Type.DOUBLE_ARRAY, [])).value)
        if len(self._dock_pose) not in (0, 3):
            raise ValueError('dock_approach_pose는 [x, y, yaw]여야 합니다.')
        if not self._dock_pose:
            self.get_logger().warning('dock_approach_pose 미설정: 복귀 명령을 거절합니다.')

        self._core = ReturnDockCore(
            bool(self._dock_pose), self.get_parameter('max_retries').value,
            self.get_parameter('return_timeout_sec').value,
            self.get_parameter('nav_wait_sec').value)
        self._goals = {}  # token -> 수락된 goal handle (응답 전이면 None)

        # 명령과 보고는 유실되면 안 되므로 기본 RELIABLE QoS를 쓴다.
        self._ack_pub = self.create_publisher(String, '/amr/mission_ack', 10)
        self.create_subscription(String, '/amr/ws_command', self._on_command, 10)
        # 로봇 연결 이름은 '/' 없이 쓴다. 실행 시 __ns:=/robot3 이면 /robot3/amcl_pose가 된다.
        # AMCL은 정지 중 새 위치를 내지 않으므로 마지막 값을 받도록 TRANSIENT_LOCAL을 쓴다.
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', lambda _: self._core.on_localized(),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # 계약서 2장: /dock_status는 BEST_EFFORT.
        self.create_subscription(
            DockStatus, 'dock_status', lambda msg: self._core.on_dock_status(msg.is_docked),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._dock = ActionClient(self, DockAction, 'dock')
        self.create_timer(0.1, self._on_timer)

    def _on_timer(self):
        """0.1초마다 Nav2 연결 여부와 제한 시간을 확인한다."""
        self._core.on_nav_status(self._nav.server_is_ready())
        self._run(self._core.on_tick(time.monotonic()))

    def _on_command(self, msg):
        """PC 3 명령(브릿지가 전달한 계약 JSON)을 core에 넘긴다. 잘못된 메시지는 무시한다."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        if not isinstance(data, dict):
            self.get_logger().error('JSON 객체가 아닌 명령을 무시합니다.')
            return
        kind = data.get('type')
        mine = data.get('target_robot') in (self._robot_id, 'ALL')
        if kind == 'dispatch_emergency' and mine and data.get('event_id'):
            self._run(self._core.on_dispatch(data['event_id']))
        elif kind == 'start_patrol' and mine:
            self._run(self._core.on_start_patrol())
        elif kind == 'return_dock':
            # 명령은 한 번만 오므로 Nav2가 없어도 받아 두고, 출발만 core가 미룬다.
            self._core.on_nav_status(self._nav.server_is_ready())
            self._run(self._core.on_return_dock(data.get('event_id'), time.monotonic()))
        elif kind == 'safe_hold':
            self._run(self._core.on_safe_hold())
        elif kind == 'recover_safe_hold':
            self._run(self._core.on_recover())

    def _run(self, actions):
        """core가 정한 동작을 순서대로 실행한다."""
        for action in actions:
            if isinstance(action, Ack):
                self._publish_ack(action)
            elif isinstance(action, Navigate):
                self._send(action.token, self._nav, self._nav_goal(), lambda result: True)
            elif isinstance(action, Dock):
                # 액션이 성공해도 실제로 도킹됐는지 결과값으로 다시 확인한다.
                self._send(action.token, self._dock, DockAction.Goal(),
                           lambda result: result.is_docked)
            elif isinstance(action, Cancel):
                # 수락 전이면 handle이 없으며, 이 경우 _on_accepted에서 취소된다.
                handle = self._goals.pop(action.token, None)
                if handle is not None:
                    handle.cancel_goal_async()

    def _publish_ack(self, ack):
        """계약서 mission_ack 형식으로 발행한다. PC 3 전송은 amr_bridge_node가 맡는다."""
        self._ack_pub.publish(String(data=json.dumps({
            'type': 'mission_ack', 'event_id': ack.event_id, 'robot_id': self._robot_id,
            'mission': 'RETURN_DOCK', 'status': ack.status,
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            'detail': ack.detail})))
        self.get_logger().info(f'RETURN_DOCK {ack.status}: {ack.detail}')

    def _nav_goal(self):
        """충전독 앞 목표를 만든다. 금지구역·이격 0.30m는 Nav2 costmap이 보장해야 한다."""
        x, y, yaw = self._dock_pose
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        return goal

    def _send(self, token, client, goal, is_ok):
        """액션 목표를 보낸다. 서버가 없으면 기다리지 않고 실패로 처리한다."""
        if not client.server_is_ready():
            self.get_logger().error('액션 서버가 준비되지 않았습니다.')
            self._finish(token, False)
            return
        self._goals[token] = None
        client.send_goal_async(goal).add_done_callback(
            lambda future: self._on_accepted(token, client, future.result(), is_ok))

    def _on_accepted(self, token, client, handle, is_ok):
        """목표 수락 여부를 처리한다. 응답을 기다리는 사이 취소됐다면 곧바로 취소한다."""
        if not handle.accepted:
            self._goals.pop(token, None)
            if client is self._nav:
                self._run(self._core.on_nav_rejected(token, time.monotonic()))
            else:
                self._finish(token, False)
            return
        if token not in self._goals:
            handle.cancel_goal_async()
            return
        self._goals[token] = handle

        def on_done(future):
            response = future.result()
            self._finish(token, response.status == GoalStatus.STATUS_SUCCEEDED
                         and is_ok(response.result))
        handle.get_result_async().add_done_callback(on_done)

    def _finish(self, token, succeeded):
        self._goals.pop(token, None)
        self._run(self._core.on_result(token, succeeded, time.monotonic()))


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = ReturnDockNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
