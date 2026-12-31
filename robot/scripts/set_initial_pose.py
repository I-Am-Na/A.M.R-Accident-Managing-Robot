#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    라이다로 로봇의 현재 위치를 찾아 AMCL에 알려준다(RViz '2D Pose Estimate' 대신).
[소속 파트]    robot
[핵심 로직]    1) 라이다 한 바퀴 + 라이다 장착 위치 수신 -> 2) SLAM 지도와 맞춰 위치 계산
               -> 3) /initialpose 발행 -> 4) /amcl_pose가 보낸 위치와 맞는지 확인
               확신할 수 없으면 아무것도 보내지 않고 실패(종료 코드 1)로 끝난다.
[입출력 계약]  - Input : /<ns>/scan, /<ns>/tf_static, /<ns>/amcl_pose
               - Output: /<ns>/initialpose (켤 때 한 번. interface-contract-v1.md 2장)
[의존성/참고]  amr_navigation/scan_match.py, maps/semantic_map.json(docks)
               실행: python3 robot/scripts/set_initial_pose.py robot11 <SLAM 지도 yaml>
===============================================================================
"""

import math
from pathlib import Path
import sys
import time

ROBOT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROBOT_DIR / 'ros2_ws/src/amr_navigation'))

from amr_navigation.scan_match import ScanMatcher, ScanMatchError  # noqa: E402
from amr_navigation.shoulder_zone import load_patrol_plan  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

# 라이다와 tf를 기다리는 시간, AMCL이 새 위치를 반영하기를 기다리는 시간(초).
SENSOR_TIMEOUT = 15.0
CONFIRM_TIMEOUT = 10.0
# AMCL이 낸 위치가 보낸 위치와 이만큼(m, rad) 안이면 반영된 것으로 본다. AMCL은 받은 위치
# 주변(표준편차 0.5m, 15도)에 후보를 흩뿌린 뒤 다시 추정하므로 처음에는 조금 다르게 나온다.
# 반대쪽 자리(몇 m, 180도 차이)나 지정하기 전의 옛 위치는 이 범위로 걸러진다.
POSE_TOLERANCE = 0.5
YAW_TOLERANCE = math.radians(30)


class InitialPose(Node):
    """라이다 한 바퀴를 받아 위치를 찾고 한 번 발행한다. 로봇을 움직이지 않는다."""

    def __init__(self, namespace):
        """namespace: 로봇 이름(예: robot11)."""
        super().__init__('set_initial_pose', namespace=namespace, cli_args=[
            '--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        self.scan = None
        self.pose = None
        self.pose_time = 0.0
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._publisher = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_pose,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_scan(self, msg):
        """가장 최근 라이다 값을 기억한다."""
        self.scan = msg

    def _on_pose(self, msg):
        """AMCL이 낸 위치 (x, y, yaw)와 받은 시각을 기억한다."""
        pose = msg.pose.pose
        self.pose = (pose.position.x, pose.position.y,
                     2 * math.atan2(pose.orientation.z, pose.orientation.w))
        self.pose_time = time.monotonic()

    def confirmed(self, x, y, yaw, sent):
        """
        sent 이후 받은 AMCL 위치가 요청한 (x, y, yaw)와 맞으면 True.

        받은 시각만 보면, 예전에 저장된 위치가 뒤늦게 도착한 것을 반영된 것으로 착각한다.
        """
        if self.pose_time <= sent:
            return False
        turn = self.pose[2] - yaw
        return (math.dist(self.pose[:2], (x, y)) <= POSE_TOLERANCE
                and abs(math.atan2(math.sin(turn), math.cos(turn))) <= YAW_TOLERANCE)

    def points(self):
        """라이다 점을 로봇 기준 N x 2 배열로 바꾼다. 아직 받지 못했으면 None."""
        if self.scan is None:
            return None
        try:
            mount = self._tf.lookup_transform(
                'base_link', self.scan.header.frame_id, Time()).transform
        except TransformException:
            return None
        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + self.scan.angle_increment * np.arange(len(ranges))
        # TurtleBot4의 라이다는 90도 돌아가 달려 있어 장착 각도를 반드시 더해야 한다.
        angles += 2 * math.atan2(mount.rotation.z, mount.rotation.w)
        good = np.isfinite(ranges) & (ranges > self.scan.range_min) & (
            ranges < self.scan.range_max)
        return np.column_stack([
            mount.translation.x + ranges[good] * np.cos(angles[good]),
            mount.translation.y + ranges[good] * np.sin(angles[good])])

    def ready(self):
        """AMCL이 initialpose를 받을 수 있으면 True."""
        return self._publisher.get_subscription_count() > 0

    def publish(self, x, y, yaw):
        """찾은 위치를 AMCL에 보낸다. 분산은 RViz의 2D Pose Estimate와 같은 값이다."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self._publisher.publish(msg)

    def wait(self, condition, timeout):
        """조건이 참이 될 때까지 통신을 처리한다. 시간이 지나면 False."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return True
        return False


def main():
    """위치를 찾아 보내고, 실패하면 이유를 출력하고 종료 코드 1로 끝낸다."""
    if len(sys.argv) != 3:
        sys.exit('사용법: python3 set_initial_pose.py <로봇 이름> <SLAM 지도 yaml>')
    _, _, dock = load_patrol_plan(ROBOT_DIR / 'maps/semantic_map.json', sys.argv[1])
    rclpy.init()
    node = InitialPose(sys.argv[1])
    if not node.wait(lambda: node.points() is not None and node.ready(), SENSOR_TIMEOUT):
        sys.exit('자동 위치 찾기 실패: 라이다, tf_static, AMCL 중 하나가 연결되지 않았습니다.')
    try:
        score, x, y, yaw = ScanMatcher(sys.argv[2]).locate(node.points(), dock)
    except ScanMatchError as error:
        sys.exit(f'자동 위치 찾기 실패: {error}')
    sent = time.monotonic()
    node.publish(x, y, yaw)
    if not node.wait(lambda: node.confirmed(x, y, yaw, sent), CONFIRM_TIMEOUT):
        sys.exit('자동 위치 찾기 실패: AMCL이 위치를 반영하지 않았습니다.')
    print(f'현재 위치를 찾았습니다: x={x:.2f}, y={y:.2f}, 방향 {math.degrees(yaw) % 360:.0f}도 '
          f'(지도와 {score:.0%} 일치)')


if __name__ == '__main__':
    main()
