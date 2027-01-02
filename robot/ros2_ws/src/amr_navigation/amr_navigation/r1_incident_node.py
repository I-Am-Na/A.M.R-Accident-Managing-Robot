"""
===============================================================================
[파일 역할] R1 전용 독립 사고 관측 노드. 임무 한 건을 관측한 뒤 재보고하지 않는다.
[소속 파트] robot / amr_navigation
[핵심 로직] 동시 촬영 Vision 두 결과와 RGB 정렬 깊이·보정·TF를 묶어 판단한다.
[입출력 계약] /robot1/vision/{metric_tracks,road_observation}은 팀 시안 String JSON.
             /oakd/stereo/image_raw와 /oakd/camera_info는 RGB 광학계 정렬이 필수다.
             ~/incident_detected는 PC 내부 검토용 String이다. WS·주행 명령은 보내지 않는다.
[의존성/참고] 계약 §2·§3.1, SDD §3.1.3. ROS 2 Jazzy, TF2, NumPy, OpenCV
[실행 조건] 직선 구간의 map 진행각 forward_yaw_rad와 RGB 광학 프레임 rgb_frame을 지정한다.
===============================================================================
"""
from collections import deque
import json
from math import pi

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_navigation.r1_incident import Incident, candidates, number


def stamp(msg):
    """ROS 헤더의 촬영 시각을 Vision과 같은 초 단위로 변환한다."""
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def depth_m(msg):
    """패딩과 바이트 순서를 지키며 깊이를 m로 읽는다. 모호한 형식은 거부한다."""
    if (msg.width, msg.height) != (640, 480) or msg.encoding not in ('16UC1', '32FC1'):
        raise ValueError('깊이 해상도 또는 단위 오류')
    mm = msg.encoding == '16UC1'
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + ('u2' if mm else 'f4'))
    if msg.step < msg.width*dtype.itemsize or len(msg.data) != msg.step*msg.height:
        raise ValueError('깊이 크기 오류')
    values = np.ndarray((480, 640), dtype, msg.data, strides=(msg.step, dtype.itemsize))
    return values * .001 if mm else values


class R1IncidentNode(Node):
    """각 센서의 최근 0.5초 범위에서 같은 영상을 찾는다. 미확인 자료로는 보고하지 않는다."""

    def __init__(self, **kwargs):
        """직선 구간 설정이 빠지거나 다른 로봇 이름공간이면 시작을 거부한다."""
        super().__init__('r1_incident', **kwargs)
        self.frame = self.declare_parameter('rgb_frame', '').value.strip()
        self.forward = self.declare_parameter('forward_yaw_rad', 10.).value
        if (self.get_namespace() not in ('/', '/robot3') or not self.frame
                or not abs(self.forward) <= pi):
            raise ValueError('R1 RGB 광학 프레임과 직선 진행각(rad)을 확인하세요.')
        self.detector = Incident()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.depths, self.infos = deque(maxlen=12), deque(maxlen=12)
        self.frames = {}
        # 카메라는 BEST_EFFORT 센서 QoS, Vision은 실제 시안의 신뢰 전송과 맞춘다.
        self.create_subscription(Image, '/oakd/stereo/image_raw', lambda m: self.depths.append(m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/oakd/camera_info', lambda m: self.infos.append(m), qos_profile_sensor_data)
        for kind in ('metric_tracks', 'road_observation'):
            self.create_subscription(String, '/robot1/vision/'+kind,
                                     lambda msg, k=kind: self.receive(msg, k), 10)
        self.output = self.create_publisher(String, '~/incident_detected', 10)
        self.create_timer(.02, self.process)

    def receive(self, msg, kind):
        """검증한 R1 결과를 촬영 시각으로 짝짓는다. 손상된 입력은 연속 확인에서 제외한다."""
        if self.detector.reported:
            return
        try:
            data = json.loads(msg.data)
            t = data['source_stamp']
            if (not number(t) or t <= 0 or data['type'] != kind or data['robot_id'] != 'R1'
                    or data['image_size'] != [640, 480] or data['valid'] is not True
                    or not 0 <= self.get_clock().now().nanoseconds/1e9 - t <= .5):
                raise ValueError
            if t > self.detector.last:
                self.frames.setdefault(t, {})[kind] = data
            if len(self.frames) > 16:
                del self.frames[min(self.frames)]
                self.detector.pending.clear()
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            self.frames.clear()
            self.detector.pending.clear()

    def process(self):
        """늦게 도착하는 TF·깊이는 비동기로 재확인한다. 시각이 지난 프레임은 폐기한다."""
        for t in sorted(self.frames):
            now = self.get_clock().now().nanoseconds / 1e9
            pair = self.frames[t]
            if not 0 <= now-t <= .5 or t <= self.detector.last:
                del self.frames[t]
                self.detector.pending.clear()
                continue
            if len(pair) < 2:
                continue
            depth = min(self.depths, key=lambda m: abs(stamp(m)-t), default=None)
            info = min(self.infos, key=lambda m: abs(stamp(m)-t), default=None)
            # 10~15 Hz의 반 주기보다 좁게 잡아 인접 영상의 깊이를 섞지 않는다.
            if depth is None or info is None or max(abs(stamp(m)-t) for m in (depth, info)) > .03:
                continue
            try:
                if depth.header.frame_id != self.frame or info.header.frame_id != self.frame:
                    raise ValueError('RGB 정렬 광학 프레임 불일치')
                tf = self.tf.lookup_transform('map', self.frame, Time(nanoseconds=round(t*1e9)))
                found = candidates(pair['metric_tracks'], pair['road_observation'],
                                   depth_m(depth), info, tf.transform, self.forward)
            except TransformException:
                continue
            except (ValueError, KeyError, TypeError, OverflowError, IndexError, cv2.error) as exc:
                self.get_logger().warning(f'사고 관측 제외: {exc}', throttle_duration_sec=2.)
                found = {}
            # 한쪽만 수신한 더 오래된 영상은 이후 결과와 다시 결합하지 않는다.
            if any(old < t for old in self.frames):
                self.detector.pending.clear()
            self.frames = {s: v for s, v in self.frames.items() if s > t}
            report = self.detector.observe(t, self.get_clock().now().nanoseconds/1e9, found)
            if report:
                self.frames.clear()
                self.output.publish(String(data=json.dumps(report, allow_nan=False)))
                return


def main():
    """독립 관측만 시작한다. 종료 시 통신 자원을 해제한다."""
    rclpy.init()
    try:
        node = R1IncidentNode()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
