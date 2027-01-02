"""
===============================================================================
[파일 역할]    라이다 값에서 상대 로봇을 지워 Nav2의 장애물 지도에 넘긴다(2대 순찰 전용).
[소속 파트]    robot
[핵심 로직]    1) 상대의 지도 위치 수신 -> 2) 라이다 기준 좌표로 변환
               -> 3) 그 위치 둘레의 점만 '반사 없음'으로 바꿔 발행
               상대 위치를 모르거나 오래됐거나 너무 가까우면 아무것도 지우지 않는다.
               충돌 방지(collision_monitor)와 위치 추정은 원본 /scan을 그대로 쓴다.
[입출력 계약]  - Input : scan, peer_status(계약서 3.1 telemetry 형식의 JSON), tf
               - Output: scan_filtered (Nav2 내부용)
[의존성/참고]  pair_gap.py, launch/shoulder_keepout.launch.py
===============================================================================
"""

import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_navigation.pair_gap import read_status

# 상대 중심에서 이 거리(m) 안의 점을 지운다. 로봇 반경 0.189에 위치 오차 11cm를 더한 값.
# 위치가 이보다 더 틀리면 지워지지 않고 장애물로 남아, 로봇이 멈추는 쪽으로 작동한다.
PEER_RADIUS = 0.30
# 중심 사이가 이보다(m) 가까우면 지우지 않는다. 간격 유지가 실패한 것이므로 장애물로 봐야 한다.
# 도크 두 개의 간격이 0.70이라, 나란히 선 출발 상태는 여기에 걸리지 않는다.
MIN_DISTANCE = 0.55
# 이보다(초) 오래된 상대 위치는 쓰지 않는다(계약서 >0.5s = 끊김 기준).
STALE_AGE = 0.5


def erase_peer(ranges, angle_min, angle_step, peer):
    """
    라이다 거리 배열에서 상대 둘레의 점을 inf(반사 없음)로 바꾼 새 배열을 반환한다.

    peer: 라이다 기준 상대의 (x, y)[m]. MIN_DISTANCE보다 가까우면 원본 그대로 둔다.
    """
    ranges = np.array(ranges, dtype=np.float32)
    if math.hypot(*peer) < MIN_DISTANCE:
        return ranges
    angles = angle_min + angle_step * np.arange(len(ranges))
    good = np.isfinite(ranges)
    away = np.full(len(ranges), np.inf)
    away[good] = np.hypot(ranges[good] * np.cos(angles[good]) - peer[0],
                          ranges[good] * np.sin(angles[good]) - peer[1])
    ranges[away < PEER_RADIUS] = np.inf
    return ranges


class PeerScanFilterNode(Node):
    """
    상대 로봇을 지운 라이다 값을 내는 노드.

    필요한 이유: 갓길 폭이 60cm라, 2m 앞의 로봇이 장애물로 찍히면 길 전체가 막힌 것으로 보고
    Nav2가 반대 방향으로 한 바퀴 돌아가려 한다.
    """

    def __init__(self):
        super().__init__('peer_scan_filter_node')
        # 자기 역할. 상대는 그 반대 역할이다.
        role = self.declare_parameter('pair_role', 'follower').value
        self._peer_role = 'follower' if role == 'leader' else 'leader'
        self._peer = None
        self._peer_time = -math.inf
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._publisher = self.create_publisher(
            LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.create_subscription(String, 'peer_status', self._on_peer, qos_profile_sensor_data)
        # 라이다는 BEST_EFFORT로 온다. RELIABLE로 구독하면 받지 못한다.
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

    def _on_peer(self, msg):
        """상대의 지도 위치와 받은 시각을 기억한다. 믿을 수 없는 값이면 모르는 것으로 한다."""
        self._peer = read_status(msg.data, self._peer_role)
        self._peer_time = time.monotonic()

    def _on_scan(self, msg):
        """상대를 지워 그대로 다시 발행한다. 지울 수 없을 때도 원본은 반드시 내보낸다."""
        peer = self._locate(msg.header)
        if peer is not None:
            msg.ranges = erase_peer(
                msg.ranges, msg.angle_min, msg.angle_increment, peer).tolist()
        self._publisher.publish(msg)

    def _locate(self, header):
        """상대 위치를 라이다 기준 (x, y)로 바꾼다. 상대나 자기 위치를 모르면 None."""
        if self._peer is None or time.monotonic() - self._peer_time > STALE_AGE:
            return None
        try:
            # 도는 중에는 0.1초 차이로도 2m 앞이 10cm 어긋나므로 측정 순간의 위치를 먼저 쓴다.
            stamp = Time.from_msg(header.stamp)
            if not self._tf.can_transform('map', header.frame_id, stamp):
                stamp = Time()
            pose = self._tf.lookup_transform('map', header.frame_id, stamp).transform
        except TransformException:
            return None
        dx = self._peer['xy'][0] - pose.translation.x
        dy = self._peer['xy'][1] - pose.translation.y
        yaw = 2 * math.atan2(pose.rotation.z, pose.rotation.w)
        return (math.cos(yaw) * dx + math.sin(yaw) * dy,
                -math.sin(yaw) * dx + math.cos(yaw) * dy)


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = PeerScanFilterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
