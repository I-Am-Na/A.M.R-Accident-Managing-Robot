"""
===============================================================================
[파일 역할]    카메라 영상에서 차와 사람을 찾아 추적 번호와 함께 내부 토픽으로 내보내는 노드. R1, R2 공용.
[소속 파트]    vision
[핵심 로직]    1) 가장 새 영상만 받음 -> 2) 크기와 지연 검사 -> 3) vehicle_detector로 탐지·추적
               -> 4) JSON 발행. 믿을 수 없으면 valid=false와 이유를 보낸다 (Fail-Safe).
               사고를 확정하지 않고, 로봇을 움직이는 명령도 내지 않는다.
[입출력 계약]  - Input : /oakd/rgb/image_raw/compressed (640x480, 10~15 Hz)
               - Output: /robot1/vision/metric_tracks, R2는 /robot2/vision/metric_tracks (PC 내부용)
                         형식은 계약서에서 "팀 합의" 항목이라 임시로 std_msgs/String(JSON) 사용.
                         실제 위치(m)는 아직 계산하지 않아 position_m은 항상 null
[의존성/참고]  vehicle_detector.py, vision/configs/vehicle_detection.yaml, interface-contract-v1.md 2장
===============================================================================
"""

import json

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from vision_common.vehicle_detector import CLASSES


def message(robot_id, stamp, now, tracks=None, fault=None):
    """내보낼 내용을 만듦. 형식이 합의되면 이 함수만 바꾸면 됨.

    stamp, now: 찍은 시각과 지금(초). tracks: VehicleDetector.track()의 결과. fault: 판단을 못 한 이유
    -> dict. valid가 false이면 tracks가 비어 있어도 "아무것도 없음"이 아니라 "모름"이라는 뜻
    """
    return {
        "type": "metric_tracks", "robot_id": robot_id, "source_stamp": stamp,
        "latency_ms": round((now - stamp) * 1000, 1) if stamp else None,
        "valid": fault is None, "reason": fault or "ok", "image_size": [640, 480],
        "tracks": [{"track_id": i, "class": CLASSES[c], "confidence": round(s, 3), "box": [round(v, 1) for v in b],
                    "position_m": None} for i, c, s, b in tracks or []],
    }


class VehicleDetectionNode(Node):
    """영상을 받아 차와 사람을 발행. detector를 주면 모델 대신 씀(시험용)"""

    def __init__(self, detector=None, **kwargs):
        """파라미터: robot_id, camera_topic, output_topic, weights, conf, low_conf, stale_seconds. weights가 틀리면 시작하지 않음"""
        super().__init__("vehicle_detection_node", **kwargs)
        p = {k: self.declare_parameter(k, v).value for k, v in (
            ("robot_id", "R1"), ("camera_topic", "/oakd/rgb/image_raw/compressed"),
            ("output_topic", "/robot1/vision/metric_tracks"), ("weights", ""),
            ("conf", 0.40), ("low_conf", 0.10), ("stale_seconds", 1.0))}
        self.robot_id, self.stale = p["robot_id"], p["stale_seconds"]
        if detector is None:
            from vision_common.vehicle_detector import VehicleDetector
            detector = VehicleDetector(p["weights"], p["conf"], p["low_conf"])
            detector.track(np.zeros((480, 640, 3), np.uint8))       # 첫 추론은 느리므로 미리 실행
            detector.reset()
        self.detector = detector
        self.img, self.done, self.told, self.start = None, 0.0, 0.0, None
        # 카메라가 BEST_EFFORT로 보내므로 맞춤. depth 1: 밀린 영상은 버리고 가장 새 영상만 봐야 지연이 쌓이지 않음
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, p["camera_topic"], self.on_image, newest)
        self.pub = self.create_publisher(String, p["output_topic"], 10)
        self.create_timer(0.01, self.step)

    def now(self):
        """지금 시각(초). 녹화를 재생할 때는 use_sim_time의 시각"""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        """새 영상을 보관만 함. 추론은 step에서 해서 수신이 막히지 않게 함"""
        self.img = msg

    def send(self, **result):
        """message()의 결과를 발행"""
        self.told = self.now()
        self.pub.publish(String(data=json.dumps(message(self.robot_id, now=self.told, **result))))

    def step(self):
        """새 영상이 있으면 탐지해 발행. 끊기거나 늦거나 크기가 다르면 valid=false로 알림"""
        m, self.img, now = self.img, None, self.now()
        self.start = self.start or now
        if m is None:
            if now - max(self.done, self.start) > self.stale and now - self.told > self.stale:
                self.send(stamp=self.done, fault="no_image")
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t <= self.done:                                  # 순서가 뒤바뀐 영상
            if self.done - t < 5:
                return
            self.done = 0.0                                 # 녹화를 처음부터 다시 틀면 시각이 되돌아감
            self.detector.reset()
        if now - t > self.stale:                            # 오래된 영상으로 판단하면 지금 상황과 다를 수 있음
            if now - self.told > self.stale:
                self.send(stamp=t, fault="image_late")
            return
        self.done = t
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None or img.shape[:2] != (480, 640):      # 로봇을 다시 켜면 704x704로 돌아감. 학습은 640x480
            size = "깨진 영상" if img is None else f"{img.shape[1]}x{img.shape[0]}"
            self.get_logger().warn(f"카메라 영상: {size}. 640x480으로 맞춰 주세요.", throttle_duration_sec=5)
            self.send(stamp=t, fault="image_size")
            return
        self.send(stamp=t, tracks=self.detector.track(img))


def main():
    """노드 실행. Ctrl+C로 종료"""
    rclpy.init()
    node = VehicleDetectionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
